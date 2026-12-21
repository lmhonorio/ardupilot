"""Aproximação do dock em XY. O mapa propõe o caminho; o LiDAR libera o próximo trecho."""
from collections import deque
import math
import os

import numpy as np
from scipy.ndimage import distance_transform_edt, label
from scipy.spatial import cKDTree

from cobertura import footprint_mask
from navegacao import CELL, grid_path, observed_floor
from localizacao_xy import command, transform
from visibilidade import FREE_SCANS, VOXEL_M, voxel_observations

DOCK_PROTECTION_RADIUS_M = .05
DOCK_FLOOR_RADIUS_M = .20
TRANSIT_PROTECTION_RADIUS_M = .30
LIDAR_FLOOR_BLIND_RADIUS_M = .30


def avoidance_enabled():
    # Only an explicit opt-out disables planning on this rover.
    return os.environ.get("DOCK_AVOIDANCE") != "0"


def direct_path(entry, pose, wall, radius):
    """Fixed entry sequence, without crossing the station to get to P2."""
    xy = np.asarray(pose[:2])
    if entry.index == 0:
        p2, p1 = np.asarray(entry.points[:2])
        if math.dist(xy, p2) > 30.:
            raise ValueError('P2 fora da janela de planejamento de 30 m.')
        axis = entry.arrival.axis
        # Clip the approach segment to the dock rectangle expanded by the body.
        rear = np.asarray(wall['center'][:2])
        half = wall.get('width_m', 1.)/2 + radius
        low, high = 0., 1.
        cross = np.array([-axis[1],axis[0]])
        lateral = (rear-p1) @ cross  # o eixo de carga pode ser excêntrico
        for direction, bounds in ((axis, (-radius, (rear-p1)@axis + radius)),
                                  (cross, (lateral-half,lateral+half))):
            start, change = (xy-p1)@direction, (p2-xy)@direction
            if abs(change) < 1e-9:
                if not bounds[0] <= start <= bounds[1]:
                    break
            else:
                a,b = sorted((bound-start)/change for bound in bounds)
                low, high = max(low,a), min(high,b)
            if low > high:
                break
        else:
            raise ValueError('A reta até P2 atravessa a estação. Reposicione o rover.')
    return entry.points[entry.index:]


def immediate_contact(scan, raw, radius):
    """Brake only, in the live LiDAR frame. Never route around a saved return."""
    delta = scan[:,:2] - raw[:2]
    ahead = delta @ np.array([math.cos(raw[3]), math.sin(raw[3])])
    dist2 = np.einsum('ij,ij->i',delta,delta)
    # Maximum travel during the 600 ms watchdog interval at 0.125 m/s.
    reach = .075
    closest = np.clip(ahead, 0., reach)
    near = ((ahead > 0.) & (dist2 >= radius**2) &
            (dist2 - closest*(2*ahead-closest) <= radius**2) & np.isfinite(scan).all(axis=1))
    if not near.any():
        return False
    floor = observed_floor(scan, raw, radius)
    return bool(np.any(np.abs(scan[near,2]-floor) > .05))


def protection_radius(body_exclusion, *, docking=False):
    minimum = DOCK_PROTECTION_RADIUS_M if docking else TRANSIT_PROTECTION_RADIUS_M
    return max(minimum, body_exclusion)


def floor_radius(radius):
    """Narrowing the obstacle band must not authorize travel on unknown floor."""
    return max(DOCK_FLOOR_RADIUS_M, radius)


def obstacle_on_axis(tree, start, end, radius):
    """Distance along the segment to the first contact with a mapped XY return."""
    a,b = np.asarray(start[:2]),np.asarray(end[:2])
    length = float(np.linalg.norm(b-a))
    ids = tree.query_ball_point((a+b)*.5,length*.5+radius+1e-9)
    if not ids:
        return None
    if length == 0:
        return 0.
    delta = tree.data[ids]-a
    along = delta@((b-a)/length)
    lateral_sq = np.maximum(0.,(delta*delta).sum(axis=1)-along**2)
    chord = np.sqrt(np.maximum(0.,radius**2-lateral_sq))
    hits = (lateral_sq<=radius**2+1e-12)&(along+chord>=0.)&(along-chord<=length)
    return float(np.maximum(0.,along[hits]-chord[hits]).min()) if np.any(hits) else None


def ground_plane(points, pose, radius):
    """Estimate local ground tilt from spatially distributed low returns."""
    height = observed_floor(points,pose,radius)
    offsets = points[:,:2]-pose[:2]
    distance = np.linalg.norm(offsets,axis=1)
    nearby = points[(distance>radius)&(distance<radius+2.)&(points[:,2]<pose[2]-.05)]
    cells, inv = np.unique(np.floor(nearby[:,:2]/CELL).astype(int), axis=0, return_inverse=True)
    lowest = np.full(len(cells),np.inf)
    np.minimum.at(lowest,inv,nearby[:,2])
    xy = (cells+.5)*CELL-pose[:2]
    design = np.column_stack((xy,np.ones(len(xy))))
    flat = np.array([0.,0.,height])
    fit = flat
    for tolerance in (.10,.05,.035):
        supported = np.abs(design@fit-lowest)<=tolerance
        if supported.sum()<max(12,.55*len(cells)):
            return flat
        patch = xy[supported]
        if np.linalg.eigvalsh(np.cov(patch.T))[0]<.20**2:
            return flat
        fit = np.linalg.lstsq(design[supported],lowest[supported],rcond=None)[0]
        if np.linalg.norm(fit[:2])>.12 or abs(fit[2]-height)>.08:
            return flat
    return fit


def clear_segment(mask, lo, start, end):
    steps = 2 + math.ceil(math.dist(start, end)/(.25*CELL))
    cells = np.floor(np.linspace(start, end, steps)/CELL).astype(int)-lo
    if np.any(cells < 0) or np.any(cells >= mask.shape):
        return False
    x,y = cells.T
    return bool(mask[x,y].all() and mask[x[:-1],y[1:]].all() and mask[x[1:],y[:-1]].all())


def first_axis_contact(xy, p2, p1, allowed, corridor, lo):
    """Nearest directly accessible point of the incoming axis, upstream of P1."""
    length = math.dist(p2,p1)
    axis = (p1-p2)/length
    limit = length-.45
    offsets = np.unique(np.r_[np.clip((xy-p2)@axis,0.,limit),
                              np.arange(0.,limit,CELL),limit])
    candidates = p2+offsets[:,None]*axis
    for i in np.argsort(np.linalg.norm(candidates-xy,axis=1)):
        point = candidates[i]
        if clear_segment(allowed,lo,xy,point) and clear_segment(corridor,lo,point,p1):
            return point
    return None


class AcessoP2:
    def __init__(self, reference, approach, wall, exclusion, mapped_floor, *, native_floor=None):
        self.early_contact = approach.require_p1
        self.floor_cells = np.array(list(mapped_floor),dtype=int).reshape(-1,2)
        self.reference = reference
        self.saved_xy = cKDTree(reference[:,:2])
        self.map_min = np.floor(reference[:,:2].min(axis=0)/CELL).astype(int)
        self.map_max = np.floor(reference[:,:2].max(axis=0)/CELL).astype(int)
        if len(self.floor_cells):
            self.map_min = np.minimum(self.map_min,self.floor_cells.min(axis=0))
            self.map_max = np.maximum(self.map_max,self.floor_cells.max(axis=0))
        self.p2, p1, _ = np.array(approach.points)
        self.p1 = p1
        self.axis = approach.arrival.axis
        self.cross = np.array([-self.axis[1], self.axis[0]])
        self.rear = np.array(wall['center'][:2])
        self.width = float(wall.get('width_m', 1.))
        self.reserved_length = float((self.rear-p1) @ self.axis)
        self.radius = protection_radius(exclusion, docking=True)
        self.floor_radius = floor_radius(self.radius)
        # Re-rasterizing the survey can erase the approach in a rotated grid.
        # Certify each whole candidate cell, including the rover radius, on
        # the original survey once. Live floor and obstacles are checked below.
        self.certified_floor = np.empty((0,2),dtype=int)
        if native_floor is not None:
            padding = self.floor_radius + .75
            lo = np.floor((np.minimum(self.p2,p1)-padding)/CELL).astype(int)
            hi = np.floor((np.maximum(self.p2,p1)+padding)/CELL).astype(int)
            indices = np.indices(tuple(hi-lo+1)).reshape(2,-1).T+lo
            centres = (indices+.5)*CELL
            self.certified_floor = indices[[native_floor(xy,xy,self.floor_radius+CELL/math.sqrt(2))
                                            for xy in centres]]
        # The live self-mask must not leave a blind annulus outside the footprint.
        self.exclusion = self.radius
        # Store the saved returns near P2. For cells with multiple returns,
        # all layers must independently show a beam crossing the original point.
        self.p2_layers = []
        self.p2_indices = {}
        for index in np.flatnonzero(np.linalg.norm(reference[:,:2]-self.p2, axis=1) <= 1.8):
            key = tuple(np.floor(reference[index]/VOXEL_M).astype(int))
            indices = self.p2_indices.setdefault(key, [])
            level = len(indices)
            if level == len(self.p2_layers):
                self.p2_layers.append({})
            self.p2_layers[level][key] = reference[index]
            indices.append(index)
        self.free_votes = {}
        self.recent = deque(maxlen=12)
        self.path = []
        self.blocked_since = None
        self.staging = False
        self.waiting = False
        self.rejoin = None

    def reset(self):
        self.recent.clear()
        self.free_votes.clear()
        self.path = []
        self.blocked_since = None
        self.staging = False
        self.waiting = False
        self.rejoin = None

    def observe(self, stamp, scan, raw, correction):
        if self.recent and not 0 < stamp-self.recent[-1][0] <= .55:
            self.reset()
        while self.recent and stamp-self.recent[0][0] > 1.2:
            self.recent.popleft()
        ranges = np.linalg.norm(scan[:,:2]-raw[:2],axis=1)
        keep = (ranges >= self.exclusion) & (ranges <= 5.) & np.isfinite(scan).all(axis=1)
        cloud = transform(scan[keep],correction)
        self.recent.append((stamp, cloud))
        origin = transform(np.array([raw[:3]]), correction)[0]
        if not self.p2_indices or math.dist(origin[:2], self.p2) > 4.:
            self.free_votes.clear()
            return
        if not self.staging and self.rejoin is None and not self.free_votes:
            return
        # Missing/occluded returns never authorise passage through a saved object.
        # Clear for this approach only, after five separate through-rays.
        hits = {tuple(cell) for cell in np.unique(np.floor(cloud/VOXEL_M).astype(int), axis=0)}
        crossed = {}
        for layer in self.p2_layers:
            for key, free in voxel_observations([layer], cloud, origin, self.exclusion, None):
                if free:
                    crossed[key] = crossed.get(key, 0)+1
                else:
                    hits.add(key)
        for key in hits:
            self.free_votes.pop(key, None)
        for key, count in crossed.items():
            if key not in hits and count == len(self.p2_indices[key]):
                votes = self.free_votes.setdefault(key, deque(maxlen=FREE_SCANS))
                votes.append(stamp)


    def grids(self, pose):
        xy = np.asarray(pose[:2])
        a,b = np.floor(np.array([xy,self.p2])/CELL).astype(int)
        if math.dist(xy,self.p2) > 30.:
            raise ValueError('P2 fora da janela de planejamento de 30 m.')
        # Include the ends of mapped walls, even for a detour initially away from P2.
        # The mission itself limits displacement to 30 m. Cap memory on large maps.
        margin = math.ceil(3./CELL)
        limit = math.ceil(30./CELL)
        lower, upper = np.minimum(a,b), np.maximum(a,b)
        lo = np.clip(self.map_min-margin, lower-limit, lower-margin)
        hi = np.clip(self.map_max+margin, upper+margin, upper+limit)
        shape = tuple(hi-lo+1)
        def raster(points):
            mask = np.zeros(shape,bool)
            cells = np.floor(points[:,:2]/CELL).astype(int)-lo
            cells = cells[((cells>=0)&(cells<shape)).all(axis=1)]
            mask[tuple(cells.T)] = True
            return mask
        if not self.recent:
            raise ValueError('Aguardando varredura do MID360 para planejar até P2.')
        points = np.concatenate([cloud for _,cloud in self.recent])
        slope_x,slope_y,floor = ground_plane(points,pose,self.radius)
        def above_ground(cloud):
            dx = cloud[:,0]-xy[0]
            dy = cloud[:,1]-xy[1]
            return cloud[:,2]-(floor+dx*slope_x+dy*slope_y)
        z = above_ground(points)
        ground = raster(points[np.abs(z)<=.05])
        # Saved obstacle geometry and measured floor coverage are independent.
        fixed = np.abs(self.reference[:,2]-floor) > .05
        near = np.linalg.norm(self.reference[:,:2]-xy,axis=1)<=self.radius+2.
        fixed[near] = np.abs(above_ground(self.reference[near]))>.05
        stamp = self.recent[-1][0]
        for key, votes in self.free_votes.items():
            if len(votes) == FREE_SCANS and stamp-votes[0] <= 2.:
                fixed[self.p2_indices[key]] = False
        static = self.reference[fixed]
        obstacles = np.vstack((static[:,:2], points[np.abs(z)>.05,:2]))
        blocked = raster(obstacles)
        x,y = np.ogrid[:shape[0],:shape[1]]
        dx = (x+lo[0]+.5)*CELL-self.rear[0]
        dy = (y+lo[1]+.5)*CELL-self.rear[1]
        along = -(dx*self.axis[0]+dy*self.axis[1])
        side = dx*self.cross[0]+dy*self.cross[1]
        station = ((along >= -CELL/2) & (along <= self.reserved_length+CELL/2)
                    & (np.abs(side) <= self.width/2+CELL/2))
        survey = np.zeros(shape, dtype=bool)
        indices = self.floor_cells-lo
        indices = indices[((indices>=0)&(indices<shape)).all(axis=1)]
        survey[tuple(indices.T)] = True
        clearance = self.radius+math.sqrt(2)*CELL
        corridor = footprint_mask(survey,self.floor_radius)
        certified = self.certified_floor-lo
        certified = certified[((certified>=0)&(certified<shape)).all(axis=1)]
        corridor[tuple(certified.T)] = True
        survey[tuple(certified.T)] = True
        if not corridor[tuple(a-lo)]:
            raise ValueError('Piso desconhecido na partida ou na área de proteção. Mapeie o piso e salve o mapa por ID.')
        if len(obstacles):
            # In narrow passages, quantising both the return and the rover can
            # close a real gap. Resolve borderline cells against the actual XY.
            grid_distance = distance_transform_edt(~blocked)*CELL
            border = np.argwhere(corridor & (grid_distance <= clearance) &
                                 (grid_distance >= self.radius))
            corridor &= grid_distance > clearance
            if len(border):
                centres = (border+lo+.5)*CELL
                nearest, _ = cKDTree(obstacles).query(centres)
                corridor[tuple(border.T)] = nearest > self.radius+CELL/math.sqrt(2)

        distance = np.hypot((x+lo[0]+.5)*CELL-xy[0],(y+lo[1]+.5)*CELL-xy[1])
        # Changing obstacle clearance does not change the sensor's blind area.
        # Only surveyed floor can fill that area. Obstacles still veto it.
        ground_distance = distance_transform_edt(~ground)*CELL
        blind_radius = max(self.radius, LIDAR_FLOOR_BLIND_RADIUS_M)
        floor_seen = (ground_distance <= .23) | (survey & (distance <= blind_radius))
        # At the sensor mount the nearest ground returns form a ring. Credit only
        # already surveyed floor in that near field, supported by adjacent live
        # ground. Positive and negative obstacles still veto the entire footprint.
        near_field = min(.75, max(self.radius, pose[2]-floor)+CELL)
        floor_seen |= survey & (distance <= near_field) & (ground_distance <= .23+CELL*math.sqrt(2))
        self.axis_corridor = corridor
        allowed = corridor & (distance_transform_edt(~station)*CELL > clearance)
        floor_clearance = self.floor_radius+math.sqrt(2)*CELL
        self.live_corridor = (distance_transform_edt(floor_seen)*CELL > floor_clearance) & corridor
        local = self.live_corridor & allowed
        allowed &= (distance > 1.25) | local
        if not local[tuple(a-lo)]:
            raise ValueError('Sem folga ou sem piso observado ao redor do rover no acesso a P2.')
        return allowed,local,lo

    def route_to(self, xy, goal, allowed, lo):
        if clear_segment(allowed, lo, xy, goal):
            return [goal.tolist()]

        if self.path and np.allclose(self.path[-1], goal, atol=1e-6):
            while len(self.path) > 1 and math.dist(xy, self.path[0]) < .14:
                self.path.pop(0)
            vertices = [xy, *self.path]
            if all(clear_segment(allowed, lo, a, b) for a, b in zip(vertices, vertices[1:])):
                return self.path

        a, b = np.floor(np.array([xy, goal])/CELL).astype(int)-lo
        cells = grid_path(allowed, tuple(a), tuple(b), lo)
        vertices = [xy, *cells, goal.tolist()]
        path = []
        i = 0
        while i < len(vertices)-1:
            j = i+1
            if not clear_segment(allowed, lo, vertices[i], vertices[j]):
                raise ValueError('Sem corredor contínuo para P2.')
            while j+1 < len(vertices) and clear_segment(allowed, lo, vertices[i], vertices[j+1]):
                j += 1
            path.append(vertices[j])
            i = j
        return path

    def step(self, pose):
        xy = np.asarray(pose[:2])
        allowed, local, lo = self.grids(pose)
        # Four-connected components also describe our eight-neighbour graph,
        # whose diagonal moves require both adjacent cardinal cells to be free.
        regions, _ = label(allowed)
        start, end = np.floor(np.array([xy,self.p2])/CELL).astype(int)-lo
        component = regions[tuple(start)]
        goal = self.p2
        was_staging = self.staging
        p2_reachable = regions[tuple(end)] == component
        previous_join = self.rejoin
        self.rejoin = None
        # Once committed to a bypass, retain a still-free join rather than turning
        # back towards P2 on a single scan. Retry the nominal P2 if the join closes.
        if self.early_contact and previous_join is None:
            contact = first_axis_contact(xy,self.p2,self.p1,allowed,self.axis_corridor,lo)
            if contact is not None and math.dist(contact,self.p2) > .01:
                previous_join = contact
        if not p2_reachable or previous_join is not None:
            candidates = []
            if previous_join is not None:
                candidates.append(previous_join)
            if not p2_reachable:
                along = np.arange(CELL, math.dist(self.p2, self.p1)-.4+1e-9, CELL)
                candidates.extend(self.p2+along[:,None]*self.axis)
            for join in candidates:
                cell = tuple(np.floor(join/CELL).astype(int)-lo)
                if (regions[cell] == component and
                        clear_segment(self.axis_corridor, lo, join, self.p1)):
                    self.rejoin = join
                    goal = join
                    break
        self.staging = not p2_reachable and self.rejoin is None
        if self.staging:
            cells = np.argwhere(regions == component)
            centres = (cells+lo+.5)*CELL
            offsets = np.linalg.norm(centres-self.p2, axis=1)
            nearest = offsets.argmin()
            if offsets[nearest] > 1.5:
                raise ValueError('Sem rota até P2 ou até uma espera livre a menos de 1,50 m de P2.')
            goal = centres[nearest]
            if was_staging and self.path:
                previous = np.asarray(self.path[-1])
                cell = np.floor(previous/CELL).astype(int)-lo
                if (np.all(cell >= 0) and np.all(cell < regions.shape) and
                        regions[tuple(cell)] == component and
                        math.dist(previous, self.p2) <= min(1.5, offsets[nearest]+CELL)):
                    goal = previous
        self.path = self.route_to(xy, goal, allowed, lo)
        if self.rejoin is not None and math.dist(xy, self.rejoin) <= .21:
            ahead_on_axis = self.rejoin+.4*self.axis
            if not clear_segment(self.live_corridor, lo, xy, ahead_on_axis):
                raise ValueError('Aguardando piso e folga à frente para retomar o eixo depois de P2.')
        target = np.asarray(self.path[0])
        delta = target-xy
        dist = float(np.linalg.norm(delta))
        # Look beyond one command lifetime; no advance over unseen floor.
        ahead = xy + delta*min(1., .55/max(dist,1e-9))
        if not clear_segment(local,lo,xy,ahead):
            raise ValueError('Aguardando confirmação do piso e da folga no próximo trecho até P2.')
        v,w,_ = command(pose,target,stop_radius=.02)
        error = math.remainder(math.atan2(delta[1],delta[0])-pose[3],math.tau)
        # Turn on the spot before translating around a corner.
        if abs(error) > math.radians(10):
            v = 0.
        remaining = dist + sum(math.dist(a,b) for a,b in zip(self.path,self.path[1:]))
        self.waiting = self.staging and len(self.path) == 1 and dist <= .14
        if self.waiting:
            v = w = 0.
        return v,w,remaining
