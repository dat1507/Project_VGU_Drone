"""Pin planner outputs before the MAVLink flight-layer work.

The fixtures hold sha256 digests of standard_raw.csv/enhanced_raw.csv produced by
``research_benchmark.py plan --scenario baseline`` on branch
feature/pso-gazebo-end-to-end@7f97ea4. Any change to them means the planner changed.
"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / 'tests/fixtures/planner_regression'
SEEDS = {'warehouse': 42, 'obstacle': 42, 'random8': 43}


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class PlannerRegressionTests(unittest.TestCase):
    def check_world(self, world):
        fixture = json.loads((FIXTURES / f'{world}.json').read_text())
        seed = SEEDS[world]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / 'plan'
            process = subprocess.run(
                [sys.executable, str(ROOT / 'scripts/research_benchmark.py'), 'plan', '--world', world,
                 '--scenario', 'baseline', '--seeds', str(seed), '--output-root', str(root)],
                cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(process.returncode, 0, process.stdout + process.stderr)
            tag = root / f'plan_{world}_baseline_both_seed{seed}'
            self.assertEqual(sha256(tag / 'standard_raw.csv'), fixture['standard_raw_sha256'])
            self.assertEqual(sha256(tag / 'enhanced_raw.csv'), fixture['enhanced_raw_sha256'])

    def test_planner_outputs_unchanged_warehouse(self):
        self.check_world('warehouse')

    def test_planner_outputs_unchanged_obstacle(self):
        self.check_world('obstacle')

    def test_planner_outputs_unchanged_random8(self):
        self.check_world('random8')


if __name__ == '__main__':
    unittest.main()
