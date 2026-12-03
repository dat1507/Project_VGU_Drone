"""--mode ardupilot wiring in e2e.py, research_benchmark.py and the evidence audits."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from pso_flight_demo import e2e
from scripts import research_benchmark as benchmark

ROOT = Path(__file__).resolve().parents[2]


class E2EWiringTests(unittest.TestCase):
    def test_e2e_accepts_ardupilot_mode(self):
        args = e2e.parser().parse_args(['demo', '--world', 'w.sdf', '--start', '0', '0', '1', '--goal', '1', '1', '1',
                                        '--mode', 'ardupilot', '--headless'])
        self.assertEqual(args.mode, 'ardupilot')
        self.assertEqual(args.ardupilot_timeout, 180.)
        self.assertEqual(args.ardupilot_root.name, 'ardupilot')
        self.assertEqual(args.ardupilot_gazebo_root.name, 'ardupilot_gazebo')

    def test_doctor_accepts_ardupilot_flag(self):
        self.assertTrue(e2e.parser().parse_args(['doctor', '--ardupilot']).ardupilot)

    def test_demo_routes_ardupilot_to_its_adapter(self):
        data = benchmark.load_manifest(); world = data['worlds'][0]; scenario = world['scenarios']['baseline']
        calls = []

        def fake_execute(args, world_, env, route, output, routes=None):
            calls.append(Path(output))
            return dict(mode='ardupilot', firmware='ArduPilot SITL', success=True, status='LANDED_AFTER_ROUTE')
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'run'
            argv = benchmark.argv(data, world, scenario, 'standard', 'ardupilot', out, gui=False)[3:]
            with mock.patch('pso_flight_demo.ardupilot_adapter.execute', fake_execute), \
                    mock.patch('pso_flight_demo.px4_adapter.execute', side_effect=AssertionError('px4 used')), \
                    mock.patch.dict('os.environ', {}):
                code = e2e.main(argv)
            self.assertEqual(code, 0)
            self.assertEqual(calls, [out.resolve() / 'standard' / 'ardupilot'])
            route = json.loads((out / 'standard.json').read_text())
            self.assertEqual(route['execution']['mode'], 'ardupilot')
            self.assertEqual(route['ardupilot_attempt']['firmware'], 'ArduPilot SITL')
            self.assertNotIn('px4_attempt', route)


class BenchmarkWiringTests(unittest.TestCase):
    def test_benchmark_argv_for_ardupilot(self):
        data = benchmark.load_manifest(); world = data['worlds'][2]; scenario = world['scenarios']['baseline']
        command = benchmark.argv(data, world, scenario, 'both', 'ardupilot', Path('/tmp/example'))
        self.assertEqual(command[command.index('--mode') + 1], 'ardupilot')
        self.assertEqual(command[command.index('--ardupilot-timeout') + 1], '180')
        self.assertNotIn('--show-variants', command)
        self.assertNotIn('--px4-timeout', command)

    def test_px4_argv_unchanged(self):
        data = benchmark.load_manifest(); world = data['worlds'][2]; scenario = world['scenarios']['baseline']
        command = benchmark.argv(data, world, scenario, 'both', 'px4', Path('/tmp/example'))
        self.assertEqual(command[command.index('--px4-timeout') + 1], '180')
        self.assertNotIn('--ardupilot-timeout', command)

    def test_non_baseline_preflight_applies_to_ardupilot(self):
        self.assertTrue(benchmark.needs_candidate_preflight('ardupilot', 'demo', 'challenging'))
        self.assertTrue(benchmark.needs_candidate_preflight('px4', 'suite', 'stress'))
        self.assertFalse(benchmark.needs_candidate_preflight('ardupilot', 'demo', 'baseline'))
        self.assertFalse(benchmark.needs_candidate_preflight('replay', 'demo', 'challenging'))
        self.assertFalse(benchmark.needs_candidate_preflight('ardupilot', 'plan', 'challenging'))


class AuditWiringTests(unittest.TestCase):
    def test_audits_recognise_ardupilot_directory(self):
        from scripts import audit_random8_evidence, audit_visual_comparison
        self.assertEqual(audit_random8_evidence.FLIGHT_DIRECTORIES, {'px4': 'pso_x500', 'ardupilot': 'pso_iris'})
        self.assertEqual(audit_visual_comparison.FLIGHT_MODES, ('px4', 'ardupilot'))
        self.assertEqual(audit_visual_comparison.sample_count(dict(mode='px4', odometry_samples=5)), 5)
        self.assertEqual(audit_visual_comparison.sample_count(dict(mode='ardupilot', measured_samples=7)), 7)


if __name__ == '__main__':
    unittest.main()
