"""Evidência de espaço livre em uma varredura registrada, no referencial do mapa."""
from itertools import islice

import numpy as np
from scipy.ndimage import minimum_filter
from scipy.spatial import cKDTree


VOXEL_M = .10
FREE_SCANS = 5
FREE_WINDOW_S = 30.
DEPTH_MARGIN_M = .20
BEAM_RADIUS_M = .04


def angular_bins(vectors, horizontal):
    az = np.floor(np.degrees(np.arctan2(vectors[:, 1], vectors[:, 0]))).astype(int) % 360
    el = np.floor(np.degrees(np.arctan2(vectors[:, 2], horizontal))).astype(int) + 90
    return np.minimum(el, 179) * 360 + az


def voxel_observations(layers, returns, origin, min_range_xy, max_depth_below):
    """Yield (key, True) for measured free space and (key, False) for a depth veto.

    A key without a measurement is omitted: sparse scans give no evidence either way.
    """
    beams = returns - origin
    distances = np.linalg.norm(beams, axis=1)
    valid = distances > 1e-5
    if not valid.any():
        return
    beams, distances = beams[valid], distances[valid]
    bins = angular_bins(beams, np.hypot(beams[:, 0], beams[:, 1]))
    depth = np.full(180*360, np.inf)
    np.minimum.at(depth, bins, distances)
    # The nearest return in neighbouring directions vetoes clearing at silhouettes.
    # Azimuth wraps across 0 degrees. Elevation ends at the poles.
    nearest = minimum_filter(depth.reshape(180, 360), size=3, mode=('nearest', 'wrap')).ravel()
    directions = beams / distances[:, None]
    rays = cKDTree(directions)
    lo = np.minimum(0., beams.min(axis=0)) - BEAM_RADIUS_M
    hi = np.maximum(0., beams.max(axis=0)) + BEAM_RADIUS_M
    for layer in layers:
        keys, values = iter(layer), iter(layer.values())
        while batch := list(islice(values, 16384)):
            batch_keys = list(islice(keys, len(batch)))
            relative = np.asarray(batch) - origin
            in_view = ((relative >= lo) & (relative <= hi)).all(axis=1)
            if max_depth_below is not None:
                in_view &= relative[:, 2] >= -max_depth_below
            selected = np.flatnonzero(in_view)
            if not len(selected):
                continue
            vectors = relative[selected]
            horizontal = np.hypot(vectors[:, 0], vectors[:, 1])
            bins = angular_bins(vectors, horizontal)
            ranges = np.hypot(horizontal, vectors[:, 2])
            observed = (horizontal > min_range_xy) & np.isfinite(nearest[bins])
            blocked = nearest[bins] <= ranges + DEPTH_MARGIN_M
            for i in selected[observed & blocked]:
                yield batch_keys[i], False
            observed &= ~blocked
            selected, ranges = selected[observed], ranges[observed]
            if not len(selected):
                continue
            # Use a real beam even when jitter puts it across an angular bin boundary.
            angular_gap, idx = rays.query(relative[selected] / ranges[:, None],
                                          distance_upper_bound=np.radians(1.))
            covered = np.isfinite(angular_gap)
            selected, idx = selected[covered], idx[covered]
            ahead = distances[idx] > ranges[covered] + DEPTH_MARGIN_M
            selected, direction = selected[ahead], directions[idx[ahead]]
            along = np.einsum('ij,ij->i', relative[selected], direction)
            closest = along[:, None] * direction
            offset = relative[selected] - closest
            crossed = np.einsum('ij,ij->i', offset, offset) <= BEAM_RADIUS_M**2
            if crossed.any():
                keys_hit = [batch_keys[i] for i in selected[crossed]]
                lower = np.asarray(keys_hit) * VOXEL_M
                foot = closest[crossed] + origin
                inside = ((foot >= lower - 1e-6) & (foot <= lower + VOXEL_M + 1e-6)).all(axis=1)
                for i in np.flatnonzero(inside):
                    yield keys_hit[i], True
