"""Explicit ROS/PX4 child runtime, independent of the planner's virtualenv.

Do not install packages or modify activation scripts. Ubuntu ROS bindings and
pymavlink are already available to system Python. Remove only virtualenv paths
and redundant native Python search paths that can shadow its user packages.
"""
import importlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def runtime_environment(parent=None):
    env = dict(os.environ if parent is None else parent)
    python = env.get('PSO_PX4_PYTHON', '/usr/bin/python3')
    virtualenv = env.pop('VIRTUAL_ENV', None)
    for key in ('PYTHONHOME', '__PYVENV_LAUNCHER__'):
        env.pop(key, None)
    def in_venv(value):
        return bool(virtualenv and Path(value).is_relative_to(virtualenv))
    env['PATH'] = os.pathsep.join(p for p in env.get('PATH', os.defpath).split(os.pathsep)
                                   if p and not in_venv(p))
    # Obtain the selected interpreter's native paths without inherited overrides.
    probe_env = dict(env)
    probe_env.pop('PYTHONPATH', None)
    native = subprocess.run([python, '-c', 'import json,sys;print(json.dumps(sys.path))'],
                            env=probe_env, capture_output=True, text=True, timeout=10, check=True)
    native_paths = set(json.loads(native.stdout))
    paths = [p for p in env.get('PYTHONPATH', '').split(os.pathsep)
             if p and not in_venv(p) and p not in native_paths]
    if paths:
        env['PYTHONPATH'] = os.pathsep.join(paths)
    else:
        env.pop('PYTHONPATH', None)
    ros_setup = env.get('PSO_ROS_SETUP', '/opt/ros/jazzy/setup.bash')
    px4_setup = env.get('PSO_PX4_ROS_SETUP', str(Path.home()/'ros2_px4_ws/install/setup.bash'))
    return python, env, ros_setup, px4_setup


def worker_command(runtime, *arguments):
    python, _, ros_setup, px4_setup = runtime
    # Positional arguments preserve paths literally, including spaces/metacharacters.
    return ['bash', '--noprofile', '--norc', '-c',
            'source "$1" && source "$2" && exec "$3" -u -m pso_flight_demo.px4_worker "${@:4}"',
            'pso_worker', ros_setup, px4_setup, python, *map(str, arguments)]


def inspect_runtime():
    result = dict(ready=False)
    try:
        runtime = runtime_environment()
        process = subprocess.run(worker_command(runtime, '--check-runtime'), env=runtime[1],
                                 cwd=ROOT, capture_output=True, text=True, timeout=30)
        result.update(interpreter=runtime[0], returncode=process.returncode,
                      stdout=process.stdout, stderr=process.stderr,
                      agent=shutil.which('MicroXRCEAgent', path=runtime[1]['PATH']),
                      ros_setup=runtime[2], px4_ros_setup=runtime[3])
        if process.returncode == 0:
            result.update(json.loads(process.stdout))
            result['ready'] = bool(result['agent'])
            if not result['agent']:result['error'] = 'MicroXRCEAgent not found in child PATH'
        else:
            details=(process.stderr or process.stdout).strip().splitlines()
            result['error'] = details[-1] if details else f'Runtime probe exited {process.returncode}'
    except Exception as exc:
        result['error'] = f'{type(exc).__name__}: {exc}'
    return result


def check_imports():
    modules = {}
    for name in ('numpy', 'rclpy', 'px4_msgs.msg', 'gz.transport13', 'gz.msgs10.pose_v_pb2', 'pymavlink.mavutil'):
        module = importlib.import_module(name)
        modules[name] = str(module.__file__)
    from px4_msgs.msg import VehicleStatus, VehicleLocalPosition, VehicleCommand
    for cls in (VehicleStatus, VehicleLocalPosition, VehicleCommand):
        cls.__class__.__import_type_support__()
    return dict(ready=True, executable=sys.executable, prefix=sys.prefix, modules=modules,
                message_versions={cls.__name__:getattr(cls, 'MESSAGE_VERSION', 0)
                                  for cls in (VehicleStatus, VehicleLocalPosition, VehicleCommand)})
