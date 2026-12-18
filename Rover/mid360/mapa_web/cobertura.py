"""Cobertura de piso medido, em células XY de 15 cm. Ausência de medida é desconhecido."""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt

from navegacao import CELL, observed_floor

MAX_CELLS = 1_000_000


def floor_hits(points, pose, exclusion):
    """Only floor endpoints from a synchronized scan constitute positive evidence."""
    try:
        z = observed_floor(points, pose, exclusion)
    except ValueError:
        return set()
    near_floor = points[np.abs(points[:, 2]-z) <= .05, :2]
    distance = np.linalg.norm(near_floor-pose[:2], axis=1)
    xy = near_floor[(distance >= exclusion) & (distance <= 5.)]
    return set(map(tuple, np.unique(np.floor(xy/CELL).astype(int), axis=0)))


def runs(cells):
    """Horizontal inclusive spans [row, first column, last column]."""
    result = []
    for y, x in sorted((int(y), int(x)) for x,y in cells):
        if result and result[-1][0] == y and result[-1][2]+1 == x:
            result[-1][2] = x
        else:
            result.append([y,x,x])
    return result


def from_runs(rows):
    cells = set()
    count = 0
    for y, x, end in rows:
        if not all(isinstance(v, (int,np.integer)) and abs(v) < 10_000_000 for v in (x,y,end)) or end < x:
            raise ValueError('Grade de piso inválida.')
        count += end-x+1
        if count > MAX_CELLS:
            raise ValueError('Cobertura de piso excede o limite do mapa.')
        cells.update((i,y) for i in range(x,end+1))
    return cells


def reframe(rows, origin, rotation, offset=(0.,0.)):
    """Conservative rasterization of (saved - origin) @ rotation + offset."""
    original = from_runs(rows)
    if not original:
        return []
    r = np.asarray(rotation)[:2,:2]
    shift = np.asarray(offset)[:2] - np.asarray(origin)[:2] @ r
    if np.allclose(r,np.eye(2),atol=1e-12) and np.linalg.norm(shift)<1e-12:
        return rows
    centres = (np.array(list(original))+.5)*CELL
    seeds = np.floor((centres@r+shift)/CELL).astype(int)
    corners = np.array([[-1,-1],[-1,1],[1,-1],[1,1]])*(.5-1e-10)*CELL
    # A rotated cell intersects at most three source rows and three columns.
    # Look up source cells in batches so this also works on the companion CPU.
    def keys(cells):
        return (cells[:,0].astype(np.int64) << 32) | (cells[:,1] & 0xffffffff)
    occupied = np.sort(keys(np.array(list(original), dtype=np.int64)))
    candidates = np.unique(np.vstack([seeds+[dx,dy] for dx in (-1,0,1) for dy in (-1,0,1)]),axis=0)
    kept = []
    for chunk in np.array_split(candidates, max(1,math.ceil(len(candidates)/20000))):
        projected = (((chunk[:,None,:]+.5)*CELL+corners-shift)@r.T)/CELL
        lower = np.floor(projected.min(axis=1)).astype(int)
        upper = np.floor(projected.max(axis=1)).astype(int)
        valid = np.ones(len(chunk),bool)
        for dx in range(3):
            for dy in range(3):
                pos = lower+[dx,dy]
                query = keys(pos)
                idx = np.searchsorted(occupied,query).clip(max=len(occupied)-1)
                valid &= (pos>upper).any(axis=1) | (occupied[idx]==query)
        kept.extend(chunk[valid])
    return runs(kept)


def footprint_mask(mask, radius):
    # The outside of the supplied image is unknown, even for an all-true image.
    return distance_transform_edt(np.pad(mask,1))[1:-1,1:-1]*CELL > radius+math.sqrt(2)*CELL


def covered_segment(cells, start, end, radius):
    """Reject any unknown cell touched by the actual swept disk in continuous XY."""
    a,b = np.asarray(start[:2],float),np.asarray(end[:2],float)
    if not np.isfinite([a,b]).all() or not math.isfinite(radius) or not 0 <= radius <= 35 or math.dist(a,b)>35:
        return False
    # Include cells on both sides of an exact grid boundary (tangency is blocked).
    lower = np.floor((np.minimum(a,b)-radius)/CELL).astype(int)-1
    upper = np.floor((np.maximum(a,b)+radius)/CELL).astype(int)+1
    indices = np.indices(tuple(upper-lower+1)).reshape(2,-1).T+lower
    centres = (indices+.5)*CELL
    delta = b-a
    length_sq = delta@delta
    def distance_sq(points):
        t = np.clip(((points-a)*delta).sum(axis=1)/length_sq,0.,1.) if length_sq else 0.
        closest = a + np.asarray(t)[...,None]*delta
        return ((points-closest)**2).sum(axis=1)
    nearby = distance_sq(centres) <= (radius+CELL/math.sqrt(2)+1e-9)**2
    missing = np.array([p for p in indices[nearby] if tuple(p) not in cells])
    if not len(missing):
        return True
    low = missing*CELL
    high = low+CELL
    limit = (radius+1e-9)**2
    # A disjoint segment and square are closest at an endpoint or a square corner.
    for point in (a,b):
        gap = np.maximum(np.maximum(low-point,point-high),0.)
        if np.any((gap**2).sum(axis=1)<=limit):
            return False
    for corner in ((0,0),(1,0),(0,1),(1,1)):
        if np.any(distance_sq(low+CELL*np.array(corner))<=limit):
            return False
    # Additionally detect a segment crossing the interior of a square.
    enter,leave = np.zeros(len(low)),np.ones(len(low))
    for i in (0,1):
        if delta[i]==0:
            leave[(a[i]<low[:,i]) | (a[i]>high[:,i])] = -1.
        else:
            t,u = (low[:,i]-a[i])/delta[i],(high[:,i]-a[i])/delta[i]
            enter=np.maximum(enter,np.minimum(t,u))
            leave=np.minimum(leave,np.maximum(t,u))
    return not np.any(enter<=leave)
