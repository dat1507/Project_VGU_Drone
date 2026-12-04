"""Carrot target sliding along a certified polyline (O3b). NumPy/stdlib only.

The target always lies on the given polyline. Each update advances it by at most
``speed_mps * dt_s`` and never beyond the vehicle's arc projection plus
``lead_m``, so a slow or stopped vehicle holds the carrot (no runaway). The
projection is searched only in a window around the current progress, so a
hairpin cannot make the carrot jump to a later leg. Zero-length segments are
skipped; ``dt_s <= 0`` changes nothing.
"""
import math

import numpy as np

EPS = 1e-9


class CarrotTarget:
    def __init__(self, route, speed_mps, lead_m):
        route = np.asarray(route, dtype=float)
        if route.ndim != 2 or route.shape[1] != 3 or len(route) < 2 or not np.isfinite(route).all():
            raise ValueError('Expected finite (N>=2, 3) route')
        if not (math.isfinite(speed_mps) and speed_mps > 0 and math.isfinite(lead_m) and lead_m > 0):
            raise ValueError('speed_mps and lead_m must be finite and positive')
        self.speed_mps, self.lead_m = float(speed_mps), float(lead_m)
        self._n = len(route)
        keep = [0]
        for i in range(1, len(route)):
            if np.linalg.norm(route[i] - route[keep[-1]]) > EPS:
                keep.append(i)
        if keep[-1] != len(route) - 1:
            keep[-1] = len(route) - 1  # end on the true final vertex (within EPS of the last kept one)
        self._index = np.array(keep)
        self._points = route[keep]
        lengths = np.linalg.norm(np.diff(self._points, axis=0), axis=1)
        self._arc = np.r_[0.0, np.cumsum(lengths)]
        self.total_m = float(self._arc[-1])
        self.progress_m = 0.0

    @property
    def finished(self):
        return self.progress_m >= self.total_m - 1e-12

    @property
    def next_index(self):
        if len(self._points) < 2 or self.finished:
            return self._n - 1
        segment = int(np.searchsorted(self._arc, self.progress_m, side='right')) - 1
        segment = min(max(segment, 0), len(self._points) - 2)
        return int(max(1, min(self._index[segment + 1], self._n - 1)))

    def point_at(self, s):
        if len(self._points) < 2 or self.total_m <= 0:
            return self._points[-1].copy()
        s = min(max(float(s), 0.0), self.total_m)
        if s >= self.total_m:
            return self._points[-1].copy()
        segment = min(int(np.searchsorted(self._arc, s, side='right')) - 1, len(self._points) - 2)
        length = self._arc[segment + 1] - self._arc[segment]
        t = (s - self._arc[segment]) / length
        return self._points[segment] + t * (self._points[segment + 1] - self._points[segment])

    def _project(self, position, low, high):
        """Arc length of the point closest to ``position`` within arc window [low, high]."""
        best_s, best_d = low, math.inf
        for k in range(len(self._points) - 1):
            a0, a1 = self._arc[k], self._arc[k + 1]
            if a1 < low or a0 > high:
                continue
            p0, p1 = self._points[k], self._points[k + 1]
            direction = p1 - p0
            length = a1 - a0
            t = float(np.dot(position - p0, direction)) / (length * length)
            t = min(max(t, (max(low, a0) - a0) / length), (min(high, a1) - a0) / length)
            distance = float(np.linalg.norm(p0 + t * direction - position))
            if distance < best_d:
                best_s, best_d = a0 + t * length, distance
        return best_s

    def update(self, position_enu, dt_s):
        position = np.asarray(position_enu, dtype=float)
        if not (math.isfinite(dt_s) and dt_s > 0) or not np.isfinite(position).all() or self.total_m <= 0:
            return self.point_at(self.progress_m)
        step = self.speed_mps * dt_s
        projection = self._project(position, max(0.0, self.progress_m - self.lead_m),
                                   self.progress_m + self.lead_m + step)
        candidate = min(self.progress_m + step, projection + self.lead_m, self.total_m)
        self.progress_m = max(self.progress_m, candidate)
        return self.point_at(self.progress_m)
