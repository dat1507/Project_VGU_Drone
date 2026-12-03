"""ArduPilot SITL runtime helpers: port refusal, measured command line, runtime probe."""
import json
import os
from pathlib import Path
import re
import shlex
import socket
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

from pso_flight_demo import ardupilot_runtime as runtime
from pso_flight_demo.gazebo_runner import GazeboSession
from pso_flight_demo.sensor_witness import SensorWitness
from pso_flight_demo.tests.test_sensor_witness import FakeNode

ROOT = Path(__file__).resolve().parents[2]
FINDINGS = ROOT / 'docs/ardupilot_sitl_findings.md'


def documented_command():
    match = re.search(r'Exact arducopter command line: `([^`]+)`', FINDINGS.read_text())
    return shlex.split(match.group(1))


class PortTests(unittest.TestCase):
    def test_ports_in_use_refused_tcp(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(('127.0.0.1', 0)); sock.listen(1); port = sock.getsockname()[1]
            with self.assertRaisesRegex(RuntimeError, f'PORT_IN_USE:{port}'):
                runtime.ensure_ports_free((port,))

    def test_ports_in_use_refused_udp(self):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
            with self.assertRaisesRegex(RuntimeError, f'PORT_IN_USE:{port}'):
                runtime.ensure_ports_free((port,))

    def test_free_port_accepted(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(('127.0.0.1', 0)); port = sock.getsockname()[1]
        runtime.ensure_ports_free((port,))

    def test_port_listening_reads_kernel_table_without_connecting(self):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(('127.0.0.1', 0)); sock.listen(1); port = sock.getsockname()[1]
            self.assertTrue(runtime.port_listening(port))
            sock.settimeout(0)
            with self.assertRaises(BlockingIOError):
                sock.accept()  # nobody connected to probe the port
        self.assertFalse(runtime.port_listening(port))


class CommandTests(unittest.TestCase):
    def test_arducopter_command_matches_findings(self):
        documented = documented_command()
        root = Path(documented[0]).parents[3]
        command = runtime.arducopter_command(root)
        self.assertEqual(command, documented)
        self.assertIn('JSON', command[command.index('--model') + 1])
        self.assertIn('--defaults', command)
        self.assertIn('-I0', command)

    def test_home_is_optional_and_explicit(self):
        command = runtime.arducopter_command(Path('/x/ardupilot'), home='-35.36,149.16,584,0')
        self.assertEqual(command[-1], '--home=-35.36,149.16,584,0')

    def test_only_instance_zero_matches_plugin_port(self):
        with self.assertRaises(ValueError):
            runtime.arducopter_command(Path('/x/ardupilot'), instance=1)


class InspectRuntimeTests(unittest.TestCase):
    def test_inspect_runtime_reports_missing(self):
        missing = '/nonexistent/pso_ardupilot_root'
        with mock.patch.dict(os.environ, {'PSO_ARDUPILOT_ROOT': missing}):
            result = runtime.inspect_runtime()
        self.assertFalse(result['ready'])
        self.assertIn(missing, result['error'])

    def test_worker_interpreter_is_system_python_without_venv(self):
        env = {'PATH': '/v/bin:/usr/bin', 'VIRTUAL_ENV': '/v', 'PYTHONPATH': '/usr/lib/python3/dist-packages'}
        python, child = runtime.worker_environment(env)
        self.assertEqual(python, '/usr/bin/python3')
        self.assertNotIn('VIRTUAL_ENV', child)
        self.assertNotIn('/v/bin', child['PATH'].split(os.pathsep))
        command = runtime.worker_command(python, '/tmp/flight_config.json')
        self.assertEqual(command, ['/usr/bin/python3', '-u', '-m', 'pso_flight_demo.ardupilot_worker',
                                   '/tmp/flight_config.json'])

    def test_check_imports_lists_worker_modules(self):
        from pso_flight_demo.ardupilot_worker import check_imports
        report = check_imports()
        self.assertTrue(report['ready'])
        self.assertEqual(set(report['modules']),
                         {'numpy', 'pymavlink.mavutil', 'gz.transport13', 'gz.msgs10.pose_v_pb2'})


class SessionAndWitnessTests(unittest.TestCase):
    def test_gazebo_session_adds_model_and_plugin_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            world = Path(tmp) / 'w.sdf'
            world.write_text('<sdf version="1.9"><world name="w"></world></sdf>')
            session = GazeboSession(world, Path(tmp) / 'out', model_paths=['/m1', '/m2'], plugin_paths=['/p1'])
            self.assertIn('/m1', session.env['GZ_SIM_RESOURCE_PATH'].split(os.pathsep))
            self.assertIn('/m2', session.env['GZ_SIM_RESOURCE_PATH'].split(os.pathsep))
            self.assertIn('/p1', session.env['GZ_SIM_SYSTEM_PLUGIN_PATH'].split(os.pathsep))

    def test_gazebo_session_defaults_unchanged(self):
        with tempfile.TemporaryDirectory() as tmp:
            world = Path(tmp) / 'w.sdf'
            world.write_text('<sdf version="1.9"><world name="w"></world></sdf>')
            with mock.patch.dict(os.environ, {'GZ_SIM_RESOURCE_PATH': '', 'GZ_SIM_SYSTEM_PLUGIN_PATH': ''}):
                old = GazeboSession(world, Path(tmp) / 'a')
                new = GazeboSession(world, Path(tmp) / 'b', model_paths=(), plugin_paths=())
            self.assertEqual(old.env['GZ_SIM_RESOURCE_PATH'], new.env['GZ_SIM_RESOURCE_PATH'])
            self.assertEqual(old.env['GZ_SIM_SYSTEM_PLUGIN_PATH'], new.env['GZ_SIM_SYSTEM_PLUGIN_PATH'])

    def test_sensor_witness_custom_streams(self):
        with tempfile.TemporaryDirectory() as tmp:
            node = FakeNode(); sim = SimpleNamespace(name='w', output=Path(tmp), node=node)
            streams = runtime.sensor_streams('w', 'pso_iris')
            witness = SensorWitness(sim, streams=streams); report = witness.wait(timeout=0)
            self.assertEqual(list(report), ['imu'])
            self.assertEqual(report['imu']['topic'],
                             '/world/w/model/pso_iris/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu')
            self.assertTrue(json.loads((Path(tmp) / 'sensor_preflight.json').read_text())['ready'])
            witness.close(); self.assertEqual(len(node.removed), 1)


if __name__ == '__main__':
    unittest.main()
