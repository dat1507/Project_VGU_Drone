"""CarrotTarget: a rate-limited target that slides along a certified polyline (O3b)."""
from contextlib import redirect_stderr
import importlib.util
import io
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from pso_flight_demo.carrot import CarrotTarget

ROOT = Path(__file__).resolve().parents[2]
ROUTE = np.array([[0.0, 0.0, 1.5], [2.0, 0.0, 1.5], [2.0, 2.0, 1.5], [5.0, 2.0, 2.0]])


def on_polyline(route, point):
    a, b = route[:-1], route[1:]
    d = b - a
    den = np.maximum((d * d).sum(1), 1e-300)
    t = np.clip(((point - a) * d).sum(1) / den, 0, 1)
    return float(np.linalg.norm(a + t[:, None] * d - point, axis=1).min())


class CarrotTests(unittest.TestCase):
    def test_ideal_vehicle_target_on_polyline_and_monotone(self):
        carrot = CarrotTarget(ROUTE, speed_mps=1.0, lead_m=1.5)
        position, previous = ROUTE[0].copy(), 0.0
        for _ in range(2000):
            target = carrot.update(position, 0.05)
            self.assertLessEqual(on_polyline(ROUTE, target), 1e-9)
            self.assertGreaterEqual(carrot.progress_m, previous)
            self.assertLessEqual(carrot.progress_m - previous, 1.0 * 0.05 + 1e-12)
            self.assertTrue(1 <= carrot.next_index <= len(ROUTE) - 1)
            previous = carrot.progress_m
            step = target - position
            norm = np.linalg.norm(step)
            position = target if norm <= 0.04 else position + step / norm * 0.04  # 0.8 m/s vehicle
            if carrot.finished:
                break
        self.assertTrue(carrot.finished)
        np.testing.assert_allclose(carrot.update(position, 0.05), ROUTE[-1], atol=1e-12)
        self.assertEqual(carrot.next_index, len(ROUTE) - 1)
        self.assertAlmostEqual(carrot.total_m, float(np.linalg.norm(np.diff(ROUTE, axis=0), axis=1).sum()))

    def test_stationary_vehicle_does_not_run_away(self):
        carrot = CarrotTarget(ROUTE, speed_mps=2.0, lead_m=1.5)
        for _ in range(500):
            carrot.update(ROUTE[0], 0.1)
        self.assertAlmostEqual(carrot.progress_m, 1.5, places=9)
        self.assertFalse(carrot.finished)

    def test_vehicle_off_polyline(self):
        carrot = CarrotTarget(ROUTE, speed_mps=1.0, lead_m=1.5)
        for _ in range(200):
            target = carrot.update(np.array([1.0, -2.0, 1.5]), 0.1)
            self.assertTrue(np.isfinite(target).all())
        # Vehicle projects to arc 1.0 on the first segment: progress capped at 1.0 + lead.
        self.assertLessEqual(carrot.progress_m, 1.0 + 1.5 + 1e-9)

    def test_u_turn_and_tiny_segment(self):
        route = np.array([[0, 0, 2], [3, 0, 2], [3, 1e-12, 2], [0, 0.5, 2]], float)
        carrot = CarrotTarget(route, speed_mps=1.0, lead_m=1.0)
        position = route[0].copy()
        for _ in range(1000):
            target = carrot.update(position, 0.05)
            self.assertTrue(np.isfinite(target).all())
            self.assertLessEqual(on_polyline(route, target), 1e-9)
            position = target
            if carrot.finished:
                break
        self.assertTrue(carrot.finished)
        np.testing.assert_allclose(carrot.update(position, 0.05), route[-1], atol=1e-12)
        self.assertEqual(carrot.next_index, len(route) - 1)

    def test_u_turn_window_does_not_skip_ahead(self):
        # Return leg passes 0.5 m from the outgoing leg; the vehicle at the start must not
        # project onto the return leg (which would let the carrot jump to the end).
        route = np.array([[0, 0, 2], [6, 0, 2], [6, 0.5, 2], [0, 0.5, 2]], float)
        carrot = CarrotTarget(route, speed_mps=10.0, lead_m=1.0)
        for _ in range(50):
            carrot.update(route[0], 0.1)
        self.assertAlmostEqual(carrot.progress_m, 1.0, places=9)

    def test_route_shorter_than_lead(self):
        route = np.array([[0, 0, 2], [0.5, 0, 2]], float)
        carrot = CarrotTarget(route, speed_mps=1.0, lead_m=1.5)
        for _ in range(20):
            carrot.update(route[0], 0.1)
        self.assertTrue(carrot.finished)
        self.assertAlmostEqual(carrot.progress_m, 0.5)

    def test_non_positive_dt_changes_nothing(self):
        carrot = CarrotTarget(ROUTE, speed_mps=1.0, lead_m=1.5)
        carrot.update(ROUTE[0], 0.5)
        before = (carrot.progress_m, carrot.next_index, carrot.finished)
        for dt in (0.0, -1.0):
            target = carrot.update(ROUTE[0], dt)
            self.assertEqual((carrot.progress_m, carrot.next_index, carrot.finished), before)
            self.assertLessEqual(on_polyline(ROUTE, target), 1e-9)

    def test_invalid_parameters(self):
        for kwargs in (dict(speed_mps=0.0, lead_m=1.0), dict(speed_mps=1.0, lead_m=0.0),
                       dict(speed_mps=float('nan'), lead_m=1.0)):
            with self.assertRaises(ValueError):
                CarrotTarget(ROUTE, **kwargs)
        with self.assertRaises(ValueError):
            CarrotTarget(ROUTE[:1], speed_mps=1.0, lead_m=1.0)


class CliTests(unittest.TestCase):
    def test_e2e_follow_defaults_and_choices(self):
        from pso_flight_demo.e2e import parser
        base = ['demo', '--world', 'w.sdf', '--start', '0', '0', '1', '--goal', '1', '0', '1']
        args = parser().parse_args(base)
        self.assertEqual((args.follow, args.carrot_speed, args.carrot_lead), ('waypoint', 1.0, 1.5))
        args = parser().parse_args([*base, '--follow', 'carrot', '--carrot-speed', '2', '--carrot-lead', '1'])
        self.assertEqual((args.follow, args.carrot_speed, args.carrot_lead), ('carrot', 2.0, 1.0))
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            parser().parse_args([*base, '--follow', 'spline'])

    def test_adapter_follow_config(self):
        from pso_flight_demo.ardupilot_adapter import follow_config
        self.assertEqual(follow_config(SimpleNamespace(follow='carrot', carrot_speed=2.0, carrot_lead=1.0)),
                         dict(follow='carrot', carrot_speed_mps=2.0, carrot_lead_m=1.0))
        self.assertEqual(follow_config(SimpleNamespace())['follow'], 'waypoint')

    def test_benchmark_forwards_follow_flags(self):
        spec = importlib.util.spec_from_file_location('research_benchmark', ROOT / 'scripts/research_benchmark.py')
        rb = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(rb)
        data = rb.load_manifest()
        world = data['worlds'][0]
        scenario = world['scenarios']['baseline']
        command = rb.argv(data, world, scenario, 'both', 'ardupilot', Path('/tmp/x'),
                          follow='carrot', carrot_speed=2.0, carrot_lead=1.0)
        self.assertEqual(command[command.index('--follow') + 1], 'carrot')
        self.assertEqual(command[command.index('--carrot-speed') + 1], '2.0')
        self.assertEqual(command[command.index('--carrot-lead') + 1], '1.0')
        plain = rb.argv(data, world, scenario, 'both', 'ardupilot', Path('/tmp/x'))
        self.assertNotIn('--follow', plain)


if __name__ == '__main__':
    unittest.main()
