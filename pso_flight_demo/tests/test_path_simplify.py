"""Certified line-of-sight path simplification (O3a)."""
import csv
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from pso_flight_demo.geometry import AABB, FlightEnvironment, path_clearance
from pso_flight_demo.path_metrics import path_length, turn_stats
from pso_flight_demo.path_simplify import SimplifyResult, simplify_path

ROOT = Path(__file__).resolve().parents[2]
EMPTY = FlightEnvironment([], (-10, -10, 0.5), (10, 10, 6))
BLOCK = FlightEnvironment([AABB('block', (-1, -1, 0), (1, 1, 5))], (-10, -10, 0.5), (10, 10, 4.5))


class SimplifyTests(unittest.TestCase):
    def test_zigzag_in_empty_space_collapses(self):
        path = np.array([[-5, 0, 2], [-3, 1, 2], [-1, -1, 2], [1, 1, 2], [3, -1, 2], [5, 0, 2]], float)
        out = simplify_path(EMPTY, path)
        self.assertIsInstance(out, SimplifyResult)
        self.assertTrue(out.changed)
        self.assertEqual(out.original_waypoints, 6)
        np.testing.assert_allclose(out.path, [[-5, 0, 2], [5, 0, 2]])

    def test_detour_around_box_is_kept(self):
        path = np.array([[-5, 0, 2], [-3, 2.5, 2], [0, 3, 2], [3, 2.5, 2], [5, 0, 2]], float)
        self.assertFalse(BLOCK.collision_mask(path)[0])
        out = simplify_path(BLOCK, path)
        self.assertFalse(BLOCK.collision_mask(out.path)[0])
        self.assertGreater(len(out.path), 2)
        np.testing.assert_allclose(out.path[0], path[0])
        np.testing.assert_allclose(out.path[-1], path[-1])

    def test_two_points_and_repeated_points(self):
        two = np.array([[-5, 0, 2], [5, 0, 2]], float)
        out = simplify_path(EMPTY, two)
        np.testing.assert_allclose(out.path, two)
        self.assertFalse(out.changed)
        repeated = np.array([[-5, 0, 2], [-5, 0, 2], [0, 1, 2], [0, 1, 2], [5, 0, 2], [5, 0, 2]], float)
        out = simplify_path(EMPTY, repeated)
        self.assertTrue(np.isfinite(out.path).all())
        self.assertGreaterEqual(len(out.path), 2)
        self.assertTrue((np.linalg.norm(np.diff(out.path, axis=0), axis=1) > 0).all())
        self.assertLessEqual(path_length(out.path), path_length(repeated) + 1e-9)

    def test_clearance_floor_is_respected(self):
        path = np.array([[-5, 0, 2], [-3, 3, 2], [0, 3.5, 2], [3, 3, 2], [5, 0, 2]], float)
        before = float(path_clearance(BLOCK, path)[0])
        out = simplify_path(BLOCK, path, d_floor=0.3)
        self.assertGreaterEqual(float(path_clearance(BLOCK, out.path)[0]), min(before, 0.3) - 1e-9)

    def test_property_on_real_pso_paths(self):
        from pso_flight_demo.planner import PlannerConfig, run
        from pso_flight_demo.sdf_world import load_sdf
        manifest = json.loads((ROOT / 'config/research_worlds.json').read_text())
        checked = feasible = 0
        for world in manifest['worlds']:
            scenario = world['scenarios']['baseline']
            env = load_sdf(ROOT / world['sdf']).environment(scenario['start'], scenario['goal'],
                                                            world['safety']['radius_m'], world['safety']['margin_m'],
                                                            scenario.get('bounds'))
            budget = scenario.get('planning_budget', manifest['planning_budget'])
            config = PlannerConfig(swarm=20, iterations=20, n_waypoints=budget['internal_waypoints'],
                                   jitter=scenario['jitter'])
            for seed in range(7):
                plan = run(env, scenario['start'], scenario['goal'], env.lower, env.upper, 'enhanced', seed, config)
                out = simplify_path(env, plan.path)
                self.assertLessEqual(path_length(out.path), path_length(plan.path) + 1e-9)
                self.assertLessEqual(turn_stats(out.path)['turn_count'], turn_stats(plan.path)['turn_count'])
                if not env.collision_mask(plan.path)[0]:
                    self.assertFalse(env.collision_mask(out.path)[0])
                    feasible += 1
                else:
                    self.assertFalse(out.changed)
                checked += 1
        self.assertGreaterEqual(checked, 20)
        self.assertGreater(feasible, 0)


class CliTests(unittest.TestCase):
    def test_e2e_plan_selects_simplified(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'plan'
            p = subprocess.run([sys.executable, '-m', 'pso_flight_demo', 'plan', '--world',
                                str(ROOT / 'simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf'),
                                '--start', '-6', '-4', '3.2', '--goal', '6', '4', '3.2', '--algorithms', 'enhanced',
                                '--path', 'simplified', '--swarm', '20', '--iterations', '20', '--jitter', '0.4',
                                '--output', str(out)], cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            route = json.loads((out / 'enhanced.json').read_text())
            self.assertEqual(route['selected_path'], 'simplified')
            self.assertEqual(route['selected_waypoints'], route['simplified_waypoints'])
            self.assertFalse(route['simplified']['safety_inflated_collision'])
            self.assertIn('changed', route['simplification'])
            self.assertLessEqual(route['simplified']['length_m'], route['raw']['length_m'] + 1e-9)

    def test_study_simplify_columns(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = subprocess.run([sys.executable, str(ROOT / 'scripts/multi_seed_study.py'), '--worlds', 'warehouse',
                                '--algorithms', 'enhanced', '--seeds', '0', '--swarm', '10', '--iterations', '5',
                                '--simplify', '--output-root', tmp, '--label', 'unit'],
                               cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            results = next(Path(tmp).glob('stats_*_unit')) / 'results.csv'
            header = next(csv.reader(results.open()))
            self.assertEqual(header[-6:], ['s_length_m', 's_waypoints', 's_turn_count', 's_total_turn_deg',
                                           's_min_slack_m', 's_changed'])

    def test_benchmark_forwards_path(self):
        spec = importlib.util.spec_from_file_location('research_benchmark', ROOT / 'scripts/research_benchmark.py')
        rb = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(rb)
        data = rb.load_manifest()
        world = data['worlds'][0]
        scenario = world['scenarios']['baseline']
        command = rb.argv(data, world, scenario, 'both', 'plan', Path('/tmp/x'), path='simplified')
        self.assertEqual(command[command.index('--path') + 1], 'simplified')
        command = rb.argv(data, world, scenario, 'both', 'plan', Path('/tmp/x'))
        self.assertEqual(command[command.index('--path') + 1], scenario['path'])


if __name__ == '__main__':
    unittest.main()
