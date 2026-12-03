"""Certified line-of-sight simplification of a PSO polyline (O3a).

Greedy from the start: from vertex ``i`` connect to the farthest vertex ``j``
whose straight segment is free of the inflated geometry (``collision_mask``)
and keeps ``path_clearance >= min(original path slack, d_floor)``. Endpoints are
kept. The result is returned only if it is collision-free, no longer than the
original and has no more counted turns; otherwise the original is returned with
``changed=False`` and a reason. The output is a separate route; raw is untouched.
"""
from dataclasses import dataclass

import numpy as np

from .geometry import path_clearance
from .path_metrics import path_length, turn_stats


@dataclass
class SimplifyResult:
    path: np.ndarray
    changed: bool
    original_waypoints: int
    reason: str


def _dedupe(path):
    keep = np.r_[True, np.linalg.norm(np.diff(path, axis=0), axis=1) > 1e-12]
    return path[keep]


def simplify_path(env, path, d_floor=0.0, samples_per_segment=32):
    original = np.asarray(path, dtype=float)
    if original.ndim != 2 or original.shape[1] != 3 or len(original) < 2 or not np.isfinite(original).all():
        raise ValueError("Expected finite (N>=2, 3) path")
    if not np.isfinite(d_floor) or d_floor < 0:
        raise ValueError("d_floor must be finite and non-negative")
    n = len(original)

    def keep(reason):
        return SimplifyResult(original.copy(), False, n, reason)

    points = _dedupe(original)
    if len(points) < 2:
        return keep('degenerate path: fewer than two distinct points')
    if env.collision_mask(original)[0]:
        return keep('original path collides with inflated geometry; not simplified')
    threshold = min(float(path_clearance(env, points, samples_per_segment)[0]), float(d_floor))
    chosen = [0]
    i = 0
    while i < len(points) - 1:
        candidates = np.arange(i + 1, len(points))
        segments = np.stack([np.broadcast_to(points[i], (len(candidates), 3)), points[candidates]], axis=1)
        ok = ~env.collision_mask(segments)
        ok &= path_clearance(env, segments, samples_per_segment) >= threshold
        passing = candidates[ok]
        # The original next segment always qualifies (same samples, collision-free path).
        i = int(passing.max()) if len(passing) else i + 1
        chosen.append(i)
    result = points[chosen]
    if env.collision_mask(result)[0]:
        return keep('simplified path collides; original kept')
    if float(path_clearance(env, result, samples_per_segment)[0]) < threshold:
        return keep('simplified path below clearance threshold; original kept')
    if path_length(result) > path_length(original) + 1e-9:
        return keep('simplified path longer; original kept')
    if turn_stats(result)['turn_count'] > turn_stats(original)['turn_count']:
        return keep('simplified path has more counted turns; original kept')
    if len(result) == n and np.array_equal(result, original):
        return SimplifyResult(result, False, n, 'already minimal')
    return SimplifyResult(result, True, n, f'{n} -> {len(result)} waypoints')
