"""Pure path-shape metrics: length, turns and safety slack (numpy only)."""
import numpy as np

from .geometry import path_clearance


def _route(path):
    p = np.asarray(path, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 2 or not np.isfinite(p).all():
        raise ValueError("Expected finite (N>=2, 3) path")
    return p


def path_length(path):
    return float(np.linalg.norm(np.diff(_route(path), axis=0), axis=1).sum())


def turn_stats(path, threshold_deg=5.0):
    """Heading changes between consecutive non-zero segments, in degrees.

    Zero-length segments are dropped first; fewer than three distinct points
    gives all zeros. ``turn_count`` counts turns strictly above the threshold;
    ``max_turn_deg`` and ``total_turn_deg`` include every turn.
    """
    delta = np.diff(_route(path), axis=0)
    norms = np.linalg.norm(delta, axis=1)
    delta = delta[norms > 1e-12] / norms[norms > 1e-12, None]
    if len(delta) < 2:
        return dict(turn_count=0, max_turn_deg=0.0, total_turn_deg=0.0)
    cosine = np.clip((delta[:-1] * delta[1:]).sum(axis=1), -1.0, 1.0)
    angles = np.degrees(np.arccos(cosine))
    return dict(turn_count=int((angles > threshold_deg).sum()),
                max_turn_deg=float(angles.max()), total_turn_deg=float(angles.sum()))


def summarize(env, path):
    p = _route(path)
    return dict(length_m=path_length(p), waypoints=int(len(p)), **turn_stats(p),
                min_slack_m=float(path_clearance(env, p)[0]))
