"""Planejamento em piso plano no referencial camera_init."""
import heapq
import math
import time
import numpy as np
from scipy.ndimage import distance_transform_edt

CELL = .15


def observed_floor(points, pose, radius):
    """Find a flat floor supported by distinct XY cells around the LiDAR."""
    xy = points[:, :2] - pose[:2]
    distance_sq = np.einsum('ij,ij->i', xy, xy)
    nearby = points[(distance_sq > radius**2) & (distance_sq < (radius+2.)**2)
                    & (points[:, 2] < pose[2]-.05)]
    message = 'Piso plano ainda sem cobertura suficiente ao redor do LiDAR.'
    if len(nearby) < 12:
        raise ValueError(message)
    cells, index = np.unique(np.floor(nearby[:, :2]/CELL).astype(int),
                             axis=0, return_inverse=True)
    lowest = np.full(len(cells), np.inf)
    np.minimum.at(lowest, index, nearby[:, 2])
    # A wall yields few XY cells even if it produces many vertical returns.
    bins, votes = np.unique(np.rint(lowest/.05), return_counts=True)
    level = bins[np.argmax(votes)]*.05
    support = np.abs(lowest-level) <= .05
    if support.sum() < max(12, .40*len(cells)):
        raise ValueError(message)
    spread = np.cov(cells[support].T)*CELL**2
    if np.linalg.eigvalsh(spread)[0] < .20**2:
        raise ValueError(message)
    return float(np.median(lowest[support]))


def route(points, pose, goal, radius, floor_z=None, height=None, straight=False):
    path, _ = plan_route(points, pose, goal, radius, floor_z, height, straight=straight)
    return path


def plan_route(points, pose, goal, radius, floor_z=None, height=None, *, straight=False,
               allow_forward_departure=False):
    start = np.floor(np.array(pose[:2])/CELL).astype(int)
    end = np.floor(np.array(goal)/CELL).astype(int)
    if np.linalg.norm(start-end)*CELL > 30:
        raise ValueError('Escolha um destino a até 30 m.')
    # A local window bounds both memory and the time available for each plan.
    lo = np.minimum(start, end)-45
    hi = np.maximum(start, end)+45
    shape = tuple((hi-lo+1).tolist())
    grid = np.zeros(shape, bool)
    obstacle = grid.copy()
    ij = np.floor(points[:, :2]/CELL).astype(int)-lo
    ok = np.all((ij >= 0) & (ij < shape), axis=1)
    i,j = ij[ok].T
    if floor_z is None:
        floor_z = observed_floor(points[ok], pose, radius)
    if height is None:
        height = pose[2]-floor_z+.05
    z = points[ok,2]-floor_z
    ground = np.abs(z) <= .05
    grid[i[ground],j[ground]] = True
    above = (z > .05) & (z <= height)
    obstacle[i[above],j[above]] = True
    a = tuple(start-lo)
    b = tuple(end-lo)
    # The vehicle occupies its current footprint, which obscures the floor.
    x,y = np.ogrid[:shape[0],:shape[1]]
    grid |= (x-a[0])**2+(y-a[1])**2 <= (radius/CELL+1)**2
    clearance = radius + CELL*.7
    allowed = distance_transform_edt(grid & ~obstacle)*CELL > clearance
    departure = []
    if allow_forward_departure and not straight and not allowed[a] and allowed[b]:
        heading = np.array([math.cos(pose[3]), math.sin(pose[3])])
        origin = np.asarray(pose[:2])
        towards_goal = (np.asarray(goal)-origin) @ heading
        if towards_goal >= CELL:
            # Only a straight translation increases clearance to every point
            # behind this plane. Keep lateral returns within half a cell diagonal.
            ahead = above & (((points[ok, :2]-origin) @ heading) >= -CELL*.7)
            front_obstacle = np.zeros_like(obstacle)
            front_obstacle[i[ahead], j[ahead]] = True
            forward_allowed = distance_transform_edt(grid & ~front_obstacle)*CELL > clearance
            previous = a
            # Join the ordinary all-around clearance grid before steering.
            # Check at least one cell ahead to cover the velocity command lifetime.
            for step in np.arange(CELL/4, min(towards_goal, 2*clearance+CELL)+1e-9, CELL/4):
                target = origin + step*heading
                cell = tuple(np.floor(target/CELL).astype(int)-lo)
                if not (forward_allowed[previous] and forward_allowed[cell] and
                        forward_allowed[previous[0], cell[1]] and forward_allowed[cell[0], previous[1]]):
                    break
                if step >= CELL and allowed[cell]:
                    departure = [origin.tolist(), target.tolist()]
                    a = cell
                    break
                previous = cell
    checks = ((a, pose[:2], 'Início'), (b, goal, 'Destino'))
    # An obstructed destination cannot be resolved by driving away from a rear return.
    if allow_forward_departure and not allowed[b]:
        checks = checks[::-1]
    for cell, position, label in checks:
        if allowed[cell]:
            continue
        # Explain the same inflated cells that actually caused rejection.
        near = above & (np.hypot(i-cell[0], j-cell[1])*CELL <= clearance)
        if near.any():
            offsets = points[ok, :2][near] - position
            distances = np.linalg.norm(offsets, axis=1)
            nearest = distances.argmin()
            direction = ''
            if label == 'Início':
                forward = offsets[nearest] @ [math.cos(pose[3]), math.sin(pose[3])]
                direction = ' atrás do LiDAR' if forward < 0 else ' à frente do LiDAR'
            raise ValueError(f'{label} bloqueado por retorno a {distances[nearest]:.2f} m{direction}. '
                             f'Raio de proteção {radius:.2f} m, com margem da grade.')
        raise ValueError(f'{label} sem piso observado suficiente para o raio de {radius:.2f} m '
                         'e a margem da grade.')
    if straight:
        delta = np.asarray(goal)-pose[:2]
        samples = np.linspace(pose[:2], goal, 2+math.ceil(np.linalg.norm(delta)/(.25*CELL)))
        cells = np.floor(samples/CELL).astype(int)-lo
        for previous, current in zip(cells,cells[1:]):
            # Check both neighboring cells at diagonal crossings.
            i,j=previous
            u,v=current
            if not (allowed[u,v] and allowed[i,v] and allowed[u,j]):
                raise ValueError('Corredor final bloqueado pelo LiDAR')
        return [list(pose[:2]), list(goal)], False
    queue = [(0.,0.,a)]
    parent = {a:None}
    cost = {a:0.}
    deadline = time.monotonic()+.45
    while queue and time.monotonic()<deadline:
        _,g,p = heapq.heappop(queue)
        if g != cost[p]: continue
        if p == b:
            chain = []
            while p is not None:
                chain.append(((np.array(p)+lo+.5)*CELL).tolist())
                p = parent[p]
            return departure + chain[::-1], bool(departure)
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            u,v = p[0]+dx,p[1]+dy
            if not (0<=u<shape[0] and 0<=v<shape[1] and allowed[u,v]):continue
            if dx and dy and not (allowed[u,p[1]] and allowed[p[0],v]):continue
            new = g+math.hypot(dx,dy)
            if new < cost.get((u,v),math.inf):
                cost[u,v]=new
                parent[u,v]=p
                heapq.heappush(queue,(new+math.hypot(u-b[0],v-b[1]),new,(u,v)))
    raise ValueError('Sem rota pelo piso observado.')


def steer(pose, path, goal, *, forward_departure=False):
    if math.dist(pose[:2],goal)<.22:
        return 0.,0.,True
    if forward_departure:
        return .12, 0., False
    # Follow adjacent free cells; no smoothing that cuts a corner.
    target = next((p for p in path[1:] if math.dist(pose[:2],p)>.16), goal)
    yaw = math.atan2(target[1]-pose[1],target[0]-pose[0])-pose[3]
    yaw = math.atan2(math.sin(yaw),math.cos(yaw))
    speed = .12*max(0.,1-abs(yaw)/.38)
    return speed, max(-.45,min(.45,yaw)), False
