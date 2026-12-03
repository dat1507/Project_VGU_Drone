"""enhanced_clearance: an extension (not part of the thesis reproduction)."""
from contextlib import redirect_stderr
import io
import importlib.util
from pathlib import Path
import unittest

import numpy as np

from pso_flight_demo.e2e import main as e2e_main
from pso_flight_demo.geometry import AABB, FlightEnvironment, path_clearance
from pso_flight_demo.planner import PlannerConfig, run

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('research_benchmark', ROOT / 'scripts/research_benchmark.py')
research_benchmark = importlib.util.module_from_spec(spec)
spec.loader.exec_module(research_benchmark)

START, GOAL = (-5.0, 0.0, 2.0), (5.0, 0.0, 2.0)
ENV = FlightEnvironment([AABB('block', (-1, -1, 0), (1, 1, 4))], (-6, -4, 0.5), (6, 4, 3.5))


class ClearanceConfigTests(unittest.TestCase):
    def test_defaults_are_zero(self):
        config = PlannerConfig()
        self.assertEqual(config.d_safe, 0.0)
        self.assertEqual(config.clearance_weight, 0.0)

    def test_invalid_values_rejected(self):
        for kwargs in (dict(d_safe=-0.1), dict(clearance_weight=-1.0), dict(d_safe=float('nan')),
                       dict(clearance_weight=float('inf'))):
            with self.assertRaises(ValueError):
                PlannerConfig(**kwargs)

    def test_clearance_variant_requires_parameters(self):
        for config in (PlannerConfig(swarm=5, iterations=2), PlannerConfig(swarm=5, iterations=2, d_safe=0.3),
                       PlannerConfig(swarm=5, iterations=2, clearance_weight=10.0)):
            with self.assertRaises(ValueError):
                run(ENV, START, GOAL, ENV.lower, ENV.upper, 'enhanced_clearance', 0, config)


class ClearanceBehaviourTests(unittest.TestCase):
    def test_variant_keeps_more_clearance_than_enhanced(self):
        config = PlannerConfig(swarm=30, iterations=60, d_safe=0.3, clearance_weight=10.0)
        clear, enhanced = [], []
        for seed in range(5):
            a = run(ENV, START, GOAL, ENV.lower, ENV.upper, 'enhanced_clearance', seed, config)
            b = run(ENV, START, GOAL, ENV.lower, ENV.upper, 'enhanced', seed, config)
            self.assertEqual(a.algorithm, 'enhanced_clearance')
            self.assertAlmostEqual(a.raw_length, float(np.linalg.norm(np.diff(a.path, axis=0), axis=1).sum()))
            clear.append(float(path_clearance(ENV, a.path)[0]))
            enhanced.append(float(path_clearance(ENV, b.path)[0]))
        self.assertGreaterEqual(np.median(clear), np.median(enhanced))


class CliTests(unittest.TestCase):
    def test_benchmark_argv_forwards_clearance_flags(self):
        data = research_benchmark.load_manifest()
        world = data['worlds'][0]
        scenario = world['scenarios']['baseline']
        command = research_benchmark.argv(data, world, scenario, 'enhanced_clearance', 'plan', Path('/tmp/x'),
                                          d_safe=0.3, clearance_weight=10.0)
        self.assertEqual(command[command.index('--d-safe') + 1], '0.3')
        self.assertEqual(command[command.index('--clearance-weight') + 1], '10.0')
        plain = research_benchmark.argv(data, world, scenario, 'both', 'plan', Path('/tmp/x'))
        self.assertNotIn('--d-safe', plain)
        self.assertNotIn('--clearance-weight', plain)

    def test_e2e_requires_clearance_flags(self):
        base = ['plan', '--world', str(ROOT / 'simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf'),
                '--start', '-6', '-4', '3.2', '--goal', '6', '4', '3.2']
        for algorithms, extra, missing in (('enhanced_clearance', [], '--d-safe'),
                                           ('all', ['--d-safe', '0.3'], '--clearance-weight')):
            err = io.StringIO()
            with redirect_stderr(err), self.assertRaises(SystemExit) as caught:
                e2e_main([*base, '--algorithms', algorithms, *extra])
            self.assertNotEqual(caught.exception.code, 0)
            self.assertIn(missing, err.getvalue())


if __name__ == '__main__':
    unittest.main()
