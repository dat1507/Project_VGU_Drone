"""multi_seed_study.py: CSV layout, resume safety and determinism (small budget)."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / 'scripts/multi_seed_study.py'
COLUMNS = ['world', 'scenario', 'algorithm', 'seed', 'feasible', 'length_m', 'fitness',
           'convergence_iteration', 'fitness_evaluations', 'planning_time_s', 'min_slack_m',
           'waypoints', 'turn_count', 'max_turn_deg', 'total_turn_deg']
BASE = ['--worlds', 'warehouse', '--scenario', 'baseline', '--algorithms', 'standard', 'enhanced',
        '--swarm', '10', '--iterations', '5', '--label', 'unit']


def study(*extra, seeds='0-1'):
    return subprocess.run([sys.executable, str(SCRIPT), *BASE, '--seeds', seeds, *extra],
                          cwd=ROOT, capture_output=True, text=True)


def rows(directory):
    with (directory / 'results.csv').open(newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        return header, [dict(zip(header, r)) for r in reader]


def single_dir(root):
    found = sorted(Path(root).glob('stats_*_unit'))
    assert len(found) == 1, found
    return found[0]


class MultiSeedStudyTests(unittest.TestCase):
    def test_full_run_layout(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = study('--output-root', tmp)
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            out = single_dir(tmp)
            header, data = rows(out)
            self.assertEqual(header, COLUMNS)
            self.assertEqual(len(data), 4)
            config = json.loads((out / 'config.json').read_text())
            self.assertIs(config['non_manifest_budget'], True)
            self.assertIn('manifest_sha256', config)
            self.assertIn('git_commit', config)
            self.assertIn('non_manifest_budget: true', (out / 'report.md').read_text())

    def test_max_runs_then_resume(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = study('--output-root', tmp, '--max-runs', '3')
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            out = single_dir(tmp)
            self.assertEqual(len(rows(out)[1]), 3)
            p = study('--output-root', tmp, '--resume', str(out))
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            data = rows(out)[1]
            keys = [(r['world'], r['scenario'], r['algorithm'], r['seed']) for r in data]
            self.assertEqual(len(keys), 4)
            self.assertEqual(len(set(keys)), 4)
            self.assertEqual(len(list(Path(tmp).glob('stats_*'))), 1)

    def test_resume_with_different_config_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = study('--output-root', tmp, '--max-runs', '1')
            self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
            out = single_dir(tmp)
            before = {f.name: f.read_bytes() for f in out.iterdir()}
            p = study('--output-root', tmp, '--resume', str(out), seeds='0-2')
            self.assertNotEqual(p.returncode, 0)
            p = subprocess.run([sys.executable, str(SCRIPT), *BASE[:-6], '--swarm', '12', '--iterations', '5',
                                '--label', 'unit', '--seeds', '0-1', '--output-root', tmp, '--resume', str(out)],
                               cwd=ROOT, capture_output=True, text=True)
            self.assertNotEqual(p.returncode, 0)
            self.assertEqual({f.name: f.read_bytes() for f in out.iterdir()}, before)

    def test_deterministic_lengths(self):
        lengths = []
        for _ in range(2):
            with tempfile.TemporaryDirectory() as tmp:
                p = study('--output-root', tmp)
                self.assertEqual(p.returncode, 0, p.stdout + p.stderr)
                lengths.append([r['length_m'] for r in rows(single_dir(tmp))[1]])
        self.assertEqual(lengths[0], lengths[1])


if __name__ == '__main__':
    unittest.main()
