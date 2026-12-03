"""Route-tracking metrics from an existing SITL flight directory (no new flight).

Reads ``telemetry.csv``, ``flight_config.json`` and ``execution.json`` from a
``.../<algorithm>/ardupilot/`` directory. Speed, acceleration and stops are
computed over the route-following window (first ``follow`` row up to the first
``hover`` row) by finite differences on ``x/y/z_enu_m`` against ``sim_s``;
steps with ``dt <= 0`` are skipped. Obstacle distance uses every telemetry row
and the true (un-inflated) AABBs from ``flight_config.json``.
SITL measurements are not evidence of real flight.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from pso_flight_demo.geometry import AABB, points_box_distance  # noqa: E402

FIELDS = ['run_dir', 'algorithm', 'success', 'status', 'completion_time_s', 'max_speed_mps', 'max_accel_mps2',
          'stop_count', 'min_obstacle_distance_m', 'strict_envelope_ok', 'max_target_error_m',
          'route_cross_track_max_m', 'route_cross_track_rms_m']


def _rows(path):
    with path.open(newline='') as f:
        return list(csv.DictReader(f))


def track_metrics(run_dir, stop_speed_mps=0.15, stop_min_s=0.5):
    run_dir = Path(run_dir)
    rows = _rows(run_dir / 'telemetry.csv')
    config = json.loads((run_dir / 'flight_config.json').read_text())
    execution = json.loads((run_dir / 'execution.json').read_text())
    sim = np.array([float(r['sim_s']) for r in rows])
    pos = np.array([[float(r['x_enu_m']), float(r['y_enu_m']), float(r['z_enu_m'])] for r in rows])
    states = [r['state'] for r in rows]

    first_follow = next((i for i, s in enumerate(states) if s == 'follow'), None)
    first_hover = next((i for i, s in enumerate(states) if s == 'hover' and first_follow is not None
                        and i > first_follow), None)
    completion = math.nan
    max_speed = max_accel = math.nan
    stops = 0
    if first_follow is not None:
        end = first_hover if first_hover is not None else len(rows) - 1
        if first_hover is not None:
            completion = float(sim[first_hover] - sim[first_follow])
        window = slice(first_follow, end + 1)
        t, p, st = sim[window], pos[window], states[window]
        dt = np.diff(t)
        keep = dt > 0
        velocity = np.diff(p, axis=0)[keep] / dt[keep, None]
        speed = np.linalg.norm(velocity, axis=1)
        if len(speed):
            max_speed = float(speed.max())
        mid = (t[:-1] + t[1:])[keep] / 2.0
        dmid = np.diff(mid)
        ok = dmid > 0
        if ok.any():
            max_accel = float((np.linalg.norm(np.diff(velocity, axis=0), axis=1)[ok] / dmid[ok]).max())
        # Stops: maximal runs of consecutive follow intervals slower than the threshold.
        run = 0.0
        follow_start = np.array([s == 'follow' for s in st[:-1]])[keep]
        for v, d, in_follow in zip(speed, dt[keep], follow_start):
            if in_follow and v < stop_speed_mps:
                run += d
                continue
            stops += run >= stop_min_s - 1e-9
            run = 0.0
        stops += run >= stop_min_s - 1e-9
    boxes = [AABB(o['name'], tuple(o['lower']), tuple(o['upper'])) for o in config.get('obstacles', [])]
    min_distance = float(points_box_distance(pos, boxes).min()) if len(pos) else math.nan
    envelope = float(config['radius']) + float(config['margin'])
    return dict(completion_time_s=completion, max_speed_mps=max_speed, max_accel_mps2=max_accel,
                stop_count=int(stops), min_obstacle_distance_m=min_distance,
                strict_envelope_ok=bool(min_distance >= envelope),
                max_target_error_m=execution.get('max_target_error_m'),
                route_cross_track_max_m=execution.get('route_cross_track_max_m'),
                route_cross_track_rms_m=execution.get('route_cross_track_rms_m'),
                success=execution.get('success'), status=execution.get('status'),
                algorithm=config.get('algorithm'))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('run_dirs', nargs='+', type=Path)
    parser.add_argument('--csv', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.csv.exists():
        parser.error(f'{args.csv} exists; choose a new file')
    with args.csv.open('x', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=FIELDS)
        writer.writeheader()
        for run_dir in args.run_dirs:
            row = dict(run_dir=str(run_dir), **track_metrics(run_dir))
            writer.writerow({k: row.get(k) for k in FIELDS})
            print(json.dumps({k: row.get(k) for k in FIELDS}), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
