"""--bounds-inset M: plan inside bounds shrunk by M on every side; the worker keeps the manifest bounds."""
from contextlib import redirect_stderr, redirect_stdout
import csv
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from pso_flight_demo.geometry import AABB, FlightEnvironment, inset_environment

ROOT = Path(__file__).resolve().parents[2]
M = 0.25


def load_script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'scripts/{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class InsetEnvironmentTests(unittest.TestCase):
    def setUp(self):
        self.env = FlightEnvironment([AABB('b', (0, 0, 0), (1, 1, 1))], (-5, -4, 1.8), (5, 4, 3.2), 0.6, 0.25)

    def test_zero_returns_same_environment(self):
        self.assertIs(inset_environment(self.env, 0.0), self.env)

    def test_shrinks_every_side(self):
        inner = inset_environment(self.env, M)
        np.testing.assert_allclose(inner.lower, [-4.75, -3.75, 2.05])
        np.testing.assert_allclose(inner.upper, [4.75, 3.75, 2.95])
        self.assertEqual((inner.radius, inner.margin, inner.boxes), (0.6, 0.25, self.env.boxes))
        np.testing.assert_allclose(self.env.upper, [5, 4, 3.2])  # original untouched

    def test_invalid_values(self):
        for bad in (-0.1, float('nan'), float('inf'), 0.7):  # 0.7 empties the 1.4 m z range
            with self.assertRaises(ValueError):
                inset_environment(self.env, bad)


def scenario_args(name='multi_obstacle', **extra):
    data = json.loads((ROOT / 'config/research_worlds.json').read_text())
    world = next(w for w in data['worlds'] if w['id'] == 'random8')
    scenario = world['scenarios'][name]
    argv = ['plan', '--world', str(ROOT / world['sdf']), '--start', *map(str, scenario['start']),
            '--goal', *map(str, scenario['goal']), '--bounds', *map(str, scenario['bounds']),
            '--swarm', '20', '--iterations', '20', '--algorithms', 'all', '--d-safe', '0.45',
            '--clearance-weight', '10', '--path', 'raw']
    for key, value in extra.items():
        argv += [f'--{key.replace("_", "-")}', str(value)]
    return argv, scenario['bounds']


class E2EInsetTests(unittest.TestCase):
    def plan(self, seed, inset=None):
        from pso_flight_demo.e2e import main
        extra = dict(seed=seed) if inset is None else dict(seed=seed, bounds_inset=inset)
        argv, bounds = scenario_args(**extra)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        out = Path(tmp.name) / 'plan'
        with redirect_stdout(io.StringIO()):
            main([*argv, '--output', str(out)])  # small budget: some routes may be infeasible (exit 2)
        return out, np.asarray(bounds, float).reshape(2, 3)

    def test_paths_stay_inset_and_record_original_bounds(self):
        for seed in (20, 21, 26):
            out, bounds = self.plan(seed, M)
            for algorithm in ('standard', 'enhanced', 'enhanced_clearance'):
                route = json.loads((out / f'{algorithm}.json').read_text())
                np.testing.assert_allclose(route['bounds'], bounds)  # what the worker receives
                np.testing.assert_allclose(route['planning_bounds'], [bounds[0] + M, bounds[1] - M])
                self.assertEqual(route['bounds_inset_m'], M)
                for key in ('raw_waypoints', 'simplified_waypoints'):
                    points = np.asarray(route[key], float)
                    self.assertTrue((points >= bounds[0] + M - 1e-9).all(), (seed, algorithm, key))
                    self.assertTrue((points <= bounds[1] - M + 1e-9).all(), (seed, algorithm, key))

    def test_default_zero_keeps_planning_bounds(self):
        out, bounds = self.plan(20)
        route = json.loads((out / 'standard.json').read_text())
        self.assertEqual(route['bounds_inset_m'], 0.0)
        np.testing.assert_allclose(route['planning_bounds'], bounds)
        np.testing.assert_allclose(route['bounds'], bounds)
        self.assertEqual(json.loads((out / 'arguments.json').read_text())['bounds_inset'], 0.0)

    def test_cli_rejects_invalid_inset(self):
        from pso_flight_demo.e2e import main
        for bad in ('-0.1', 'nan', '0.8'):
            argv, _ = scenario_args(bounds_inset=bad)
            with tempfile.TemporaryDirectory() as tmp, redirect_stderr(io.StringIO()), \
                    redirect_stdout(io.StringIO()):
                try:
                    code = main([*argv, '--output', str(Path(tmp) / 'p')])
                except SystemExit as exc:
                    code = exc.code
            self.assertNotEqual(code, 0, bad)

    def test_endpoint_inside_inset_band_is_rejected(self):
        # cylinders_avoidance goal y=7.0 is 0.15 m from the y bound 7.15: with M=0.25 it leaves the planning volume.
        from pso_flight_demo.e2e import main
        argv, _ = scenario_args('cylinders_avoidance', bounds_inset=M)
        with tempfile.TemporaryDirectory() as tmp:
            stdout = io.StringIO()
            with redirect_stdout(stdout):
                code = main([*argv, '--output', str(Path(tmp) / 'p')])
        self.assertEqual(code, 2)
        self.assertIn("['goal'] intersects inflated obstacle or leaves planner bounds", stdout.getvalue())

    def test_worker_config_uses_original_bounds(self):
        # The ArduPilot adapter forwards route['bounds'] (manifest bounds), never planning_bounds.
        source = (ROOT / 'pso_flight_demo/ardupilot_adapter.py').read_text()
        self.assertIn("bounds=route['bounds']", source)
        self.assertNotIn('planning_bounds', source)


class BenchmarkInsetTests(unittest.TestCase):
    def test_argv_forwards_inset_only_when_given(self):
        rb = load_script('research_benchmark')
        data = rb.load_manifest()
        world = next(w for w in data['worlds'] if w['id'] == 'random8')
        scenario = world['scenarios']['multi_obstacle']
        command = rb.argv(data, world, scenario, 'all', 'ardupilot', Path('/tmp/x'), bounds_inset=0.25)
        self.assertEqual(command[command.index('--bounds-inset') + 1], '0.25')
        self.assertNotIn('--bounds-inset', rb.argv(data, world, scenario, 'all', 'ardupilot', Path('/tmp/x')))


class StudyInsetTests(unittest.TestCase):
    def run_study(self, *extra):
        mss = load_script('multi_seed_study')
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with redirect_stdout(io.StringIO()):
            code = mss.main(['--worlds', 'random8', '--scenario', 'multi_obstacle', '--algorithms', 'standard',
                             '--seeds', '20-21', '--swarm', '20', '--iterations', '20',
                             '--output-root', tmp.name, '--label', 't', *extra])
        self.assertEqual(code, 0)
        return next(Path(tmp.name).glob('stats_*_t'))

    def test_identity_and_rows(self):
        plain = json.loads((self.run_study() / 'config.json').read_text())['identity']
        self.assertNotIn('bounds_inset', plain)  # old studies stay resumable
        out = self.run_study('--bounds-inset', '0.25')
        self.assertEqual(json.loads((out / 'config.json').read_text())['identity']['bounds_inset'], 0.25)
        with (out / 'results.csv').open() as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 2)


if __name__ == '__main__':
    unittest.main()
