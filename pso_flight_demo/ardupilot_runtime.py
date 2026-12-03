"""ArduPilot SITL runtime discovery for --mode ardupilot (no installs, no parameter writes).

The arducopter command line reproduces the one sim_vehicle.py printed on the
owner's laptop (docs/ardupilot_sitl_findings.md), without MAVProxy. The
ardupilot_gazebo plugin talks to instance 0 on UDP 9002, so only instance 0 is
supported and a busy port is refused instead of killing its owner.
"""
import json
import os
from pathlib import Path
import socket
import subprocess

from .px4_runtime import runtime_environment

ROOT = Path(__file__).resolve().parents[1]
SITL_PORTS = (5760, 5762, 5763, 9002)  # SERIAL0/1/2 TCP of -I0, ardupilot_gazebo fdm_port_in
MAVLINK_PORT = 5760
DEFAULT_PYTHON = '/usr/bin/python3'


def ardupilot_root():
    return Path(os.environ.get('PSO_ARDUPILOT_ROOT', str(Path.home() / 'ardupilot'))).expanduser()


def ardupilot_gazebo_root():
    return Path(os.environ.get('PSO_ARDUPILOT_GAZEBO_ROOT', str(Path.home() / 'ardupilot_gazebo'))).expanduser()


def arducopter_command(root, instance=0, home=''):
    if instance != 0:
        raise ValueError('ardupilot_gazebo listens on UDP 9002 for instance 0 only')
    root = Path(root)
    params = root / 'Tools/autotest/default_params'
    command = [str(root / 'build/sitl/bin/arducopter'), '--model', 'JSON', '--speedup', '1', '--slave', '0',
               '--defaults', f'{params / "copter.parm"},{params / "gazebo-iris.parm"}',
               '--sim-address=127.0.0.1', f'-I{instance}']
    if home:
        command.append(f'--home={home}')
    return command


def ensure_ports_free(ports=SITL_PORTS):
    """Refuse when another process holds a port; never connects to or kills it."""
    for port in ports:
        for kind in (socket.SOCK_STREAM, socket.SOCK_DGRAM):
            with socket.socket(socket.AF_INET, kind) as sock:
                try:
                    sock.bind(('127.0.0.1', port))
                except OSError:
                    raise RuntimeError(f'PORT_IN_USE:{port} (another SITL/Gazebo session?)') from None


def port_listening(port):
    """True when a local TCP socket listens on ``port`` (kernel table; no connection is made)."""
    for table in ('/proc/net/tcp', '/proc/net/tcp6'):
        try:
            lines = Path(table).read_text().splitlines()[1:]
        except OSError:
            continue
        for line in lines:
            fields = line.split()
            if fields[3] == '0A' and int(fields[1].rsplit(':', 1)[1], 16) == port:
                return True
    return False


def worker_environment(parent=None):
    parent = dict(os.environ if parent is None else parent)
    python = parent.get('PSO_ARDUPILOT_PYTHON', DEFAULT_PYTHON)
    _, env, _, _ = runtime_environment({**parent, 'PSO_PX4_PYTHON': python})
    env.pop('PSO_PX4_PYTHON', None)
    return python, env


def worker_command(python, *arguments):
    return [python, '-u', '-m', 'pso_flight_demo.ardupilot_worker', *map(str, arguments)]


def sensor_streams(world, model):
    from gz.msgs10.imu_pb2 import IMU
    return [('imu', f'/world/{world}/model/{model}/model/iris_with_standoffs/link/imu_link/sensor/imu_sensor/imu', IMU)]


def inspect_runtime():
    root, gazebo = ardupilot_root(), ardupilot_gazebo_root()
    arducopter = root / 'build/sitl/bin/arducopter'
    plugin = gazebo / 'build/libArduPilotPlugin.so'
    result = dict(ready=False, arducopter=str(arducopter), plugin=str(plugin), modules={})
    for path, label in ((arducopter, 'arducopter binary'), (plugin, 'ArduPilotPlugin'),
                        (root / 'Tools/autotest/default_params/gazebo-iris.parm', 'gazebo-iris defaults'),
                        (gazebo / 'models/iris_with_ardupilot/model.sdf', 'iris_with_ardupilot model')):
        if not path.exists():
            result['error'] = f'Missing {label}: {path}'
            return result
    try:
        python, env = worker_environment()
        process = subprocess.run(worker_command(python, '--check-runtime'), env=env, cwd=ROOT,
                                 capture_output=True, text=True, timeout=30)
        result.update(interpreter=python, returncode=process.returncode, stdout=process.stdout, stderr=process.stderr)
        if process.returncode != 0:
            details = (process.stderr or process.stdout).strip().splitlines()
            result['error'] = details[-1] if details else f'Runtime probe exited {process.returncode}'
            return result
        result.update(json.loads(process.stdout))
        result['ready'] = True
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    return result
