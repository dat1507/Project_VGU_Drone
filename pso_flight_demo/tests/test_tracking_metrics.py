"""tracking_metrics.py on a synthetic telemetry.csv."""
import csv
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('tracking_metrics', ROOT / 'scripts/tracking_metrics.py')
tracking_metrics = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tracking_metrics)

HEADER = ['wall_s', 'sim_s', 'state', 'waypoint', 'armed', 'landed', 'nav_state', 'x_enu_m', 'y_enu_m',
          'z_enu_m', 'estimator_x', 'estimator_y', 'estimator_z', 'target_x', 'target_y', 'target_z',
          'target_error_m']


def write_run(directory, margin):
    directory = Path(directory)
    rows = [dict(sim_s=1.0, state='takeoff', x=0.0)]
    # 1 m/s for 5 s, stationary 1 s, 1 m/s for 5 s (sim time 10.0 -> 21.0), then hover.
    for t in np.round(np.arange(0.0, 11.0001, 0.1), 6):
        x = t if t <= 5 else (5.0 if t <= 6 else t - 1.0)
        rows.append(dict(sim_s=10.0 + t, state='follow', x=float(x)))
    rows.append(dict(sim_s=21.1, state='hover', x=10.0))
    rows.append(dict(sim_s=21.2, state='hover', x=10.0))
    with (directory / 'telemetry.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=HEADER)
        writer.writeheader()
        for r in rows:
            writer.writerow(dict(wall_s=r['sim_s'], sim_s=r['sim_s'], state=r['state'], waypoint=0, armed=True,
                                 landed=False, nav_state=4, x_enu_m=r['x'], y_enu_m=0.0, z_enu_m=3.0,
                                 estimator_x=r['x'], estimator_y=0.0, estimator_z=3.0, target_x=0, target_y=0,
                                 target_z=0, target_error_m=0))
    box = dict(name='b', lower=[-1.0, 0.5, 2.0], upper=[11.0, 1.5, 4.0])
    (directory / 'flight_config.json').write_text(json.dumps(dict(radius=0.3, margin=margin, obstacles=[box])))
    (directory / 'execution.json').write_text(json.dumps(dict(max_target_error_m=2.5, route_cross_track_max_m=0.2)))


class TrackMetricsTests(unittest.TestCase):
    def measure(self, margin):
        with tempfile.TemporaryDirectory() as tmp:
            write_run(tmp, margin)
            return tracking_metrics.track_metrics(tmp)

    def test_synthetic_flight(self):
        out = self.measure(0.1)
        self.assertAlmostEqual(out['completion_time_s'], 11.1, places=6)
        self.assertAlmostEqual(out['max_speed_mps'], 1.0, places=6)
        self.assertEqual(out['stop_count'], 1)
        self.assertTrue(np.isfinite(out['max_accel_mps2']))
        self.assertAlmostEqual(out['min_obstacle_distance_m'], 0.5, places=9)
        self.assertIs(out['strict_envelope_ok'], True)
        self.assertEqual(out['max_target_error_m'], 2.5)
        self.assertEqual(out['route_cross_track_max_m'], 0.2)

    def test_envelope_violation(self):
        self.assertIs(self.measure(0.3)['strict_envelope_ok'], False)


if __name__ == '__main__':
    unittest.main()
