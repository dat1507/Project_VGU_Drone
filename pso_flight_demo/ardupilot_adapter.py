"""ArduPilot SITL adapter: owned Gazebo + owned arducopter (no MAVProxy), loopback MAVLink only.

Mirrors px4_adapter.execute. Refuses to start when SITL/plugin ports are busy
and never kills processes it did not start (GazeboSession owns its children).
A SITL result is labelled mode='ardupilot', firmware='ArduPilot SITL'; it is not
evidence of readiness for real flight.
"""
import json
from pathlib import Path
import time

from .ardupilot_runtime import (MAVLINK_PORT, SITL_PORTS, ardupilot_gazebo_root, ardupilot_root, arducopter_command,
                                ensure_ports_free, inspect_runtime, port_listening, sensor_streams,
                                worker_command, worker_environment)
from .e2e import write_json
from .gazebo_runner import GazeboSession
from .px4_adapter import simulation_world

MODEL = 'pso_iris'
SPAWN_HEIGHT_M = .24
SITL_LISTEN_TIMEOUT_S = 30.


def follow_config(args):
    """Worker route-following settings; absent CLI attributes keep the waypoint default."""
    return dict(follow=getattr(args, 'follow', 'waypoint'), carrot_speed_mps=float(getattr(args, 'carrot_speed', 1.0)),
                carrot_lead_m=float(getattr(args, 'carrot_lead', 1.5)))


def execute(args, world, environment, route, output, routes=None):
    output = Path(output).resolve(); output.mkdir(parents=True, exist_ok=False)
    if args.allow_collisions:
        raise ValueError('Collision-tolerant option is restricted to replay')
    if world.floor_z is None:
        raise ValueError('ArduPilot spawning requires a supported horizontal floor')
    check = inspect_runtime()
    write_json(output / 'runtime.json', check)
    if not check['ready']:
        raise RuntimeError(f"ArduPilot SITL runtime unavailable: {check.get('error')}; inspect {output / 'runtime.json'}")
    ensure_ports_free(SITL_PORTS)
    root, gazebo_root = ardupilot_root(), ardupilot_gazebo_root()
    print(f"[{route['algorithm']}] ArduPilot SITL {check['arducopter']}; worker {check['interpreter']}; ports free", flush=True)
    derived = simulation_world(args.world, output, world.vehicle_names)
    link = f'tcp:127.0.0.1:{MAVLINK_PORT}'
    config = dict(algorithm=route['algorithm'], route=route['selected_waypoints'], world=world.name, model=MODEL,
                  link=link, timeout=args.ardupilot_timeout, output=str(output), floor_z=world.floor_z,
                  bounds=route['bounds'], radius=args.radius, margin=args.margin,
                  obstacles=[dict(name=b.name, lower=b.lower, upper=b.upper) for b in world.boxes],
                  **follow_config(args))
    write_json(output / 'flight_config.json', config)
    from .path_overlay import preview, view_points
    references = routes or [route]
    with GazeboSession(derived, output / 'gazebo', gui=args.gui, view_path=view_points(references, args.show_variants),
                       resource_paths=[Path(args.world).resolve().parent, *args.resource_path],
                       camera_pose=getattr(args, 'camera_pose', None),
                       model_paths=[gazebo_root / 'models', gazebo_root / 'worlds'],
                       plugin_paths=[gazebo_root / 'build']) as sim:
        # Planner/replay stay in the caller's venv; the MAVLink worker uses system Python.
        python, native_env = worker_environment(sim.env)
        sim.env.update({key: native_env[key] for key in ('PATH', 'PYTHONPATH') if key in native_env})
        for key in ('VIRTUAL_ENV', 'PYTHONHOME', '__PYVENV_LAUNCHER__'):
            sim.env.pop(key, None)
        if 'PYTHONPATH' not in native_env:
            sim.env.pop('PYTHONPATH', None)
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        spawn = [*route['start'][:2], world.floor_z + SPAWN_HEIGHT_M]
        from .geometry import FlightEnvironment
        placement = FlightEnvironment(world.boxes, [*environment.lower[:2], world.floor_z - .5], environment.upper,
                                      args.radius, args.margin)
        if placement.collision_mask([spawn, route['start']])[0]:
            raise ValueError('Spawn/takeoff column intersects inflated obstacles')
        overlay = preview(sim, args, references, environment, route['algorithm'])
        include = (f'<sdf version="1.9"><include><uri>model://iris_with_ardupilot</uri><name>{MODEL}</name>'
                   f'<pose>{spawn[0]} {spawn[1]} {spawn[2]} 0 0 0</pose></include></sdf>')
        sim.request('create', EntityFactory(sdf=include, name=MODEL, allow_renaming=False))
        from .sensor_witness import SensorWitness
        sim.sensor_witness = SensorWitness(sim, model=MODEL, streams=sensor_streams(world.name, MODEL))
        sim.sensor_witness.wait()
        sitl_dir = output / 'sitl'; sitl_dir.mkdir()
        sitl_command = arducopter_command(root)
        arducopter = sim.spawn_process(sitl_command, 'arducopter.log', cwd=sitl_dir)
        config.update(arducopter_pid=arducopter.pid, arducopter_command=sitl_command)
        write_json(output / 'flight_config.json', config)
        deadline = time.monotonic() + SITL_LISTEN_TIMEOUT_S
        while not port_listening(MAVLINK_PORT):
            if arducopter.poll() is not None:
                raise RuntimeError(f'arducopter exited with code {arducopter.returncode}; inspect {sim.output / "arducopter.log"}')
            if time.monotonic() > deadline:
                raise TimeoutError(f'arducopter did not listen on TCP {MAVLINK_PORT} within 30 s')
            time.sleep(.1)
        track = (output / 'measured_track.jsonl').open('w+')
        sim.handles.append(track)
        worker = sim.spawn_process(worker_command(python, output / 'flight_config.json'), 'mavlink_worker.log',
                                   cwd=Path(__file__).resolve().parents[1])
        console = (sim.output / 'mavlink_worker.log').open()
        sim.handles.append(console)
        deadline = time.monotonic() + args.ardupilot_timeout + 70
        last_capture = time.monotonic()
        print(f"[{route['algorithm']}] arducopter PID={arducopter.pid}, MAVLink {link}; waiting for readiness", flush=True)
        while worker.poll() is None and time.monotonic() < deadline:
            if arducopter.poll() is not None:
                raise RuntimeError(f'arducopter exited with code {arducopter.returncode}; inspect {sim.output / "arducopter.log"}')
            if args.gui and args.screenshots and time.monotonic() - last_capture > 10:
                from .screenshot import capture
                try:
                    capture(output / f"ardupilot_{int(time.monotonic())}.png", owner_pid=sim.gui_process.pid)
                except Exception as exc:
                    with (output / "screenshot_errors.log").open("a") as file:
                        file.write(str(exc) + "\n")
                last_capture = time.monotonic()
            for line in console.readlines():
                print(f"[{route['algorithm']}] {line.rstrip()}", flush=True)
            for line in track.readlines():
                sample = json.loads(line); overlay.track(sample['point'], source=sample['source'])
            time.sleep(.2)
        for line in console.readlines():
            print(f"[{route['algorithm']}] {line.rstrip()}", flush=True)
        console.close()
        if worker.poll() is None:
            raise TimeoutError('MAVLink worker exceeded total deadline')
        result = output / 'execution.json'
        if not result.exists():
            raise RuntimeError('MAVLink worker produced no result; inspect mavlink_worker.log')
        execution = json.loads(result.read_text())
        execution['worker_exit_code'] = worker.returncode
        execution['runtime'] = str(output / 'runtime.json')
        if worker.returncode != 0:
            execution['success'] = False
            execution['error'] = execution.get('error') or f'MAVLink worker exited {worker.returncode}'
        sim.exit_reason = 'flight_completed' if execution['success'] else 'flight_failed: ' + str(execution.get('error'))
        write_json(result, execution)
        time.sleep(args.final_hold)
        if args.gui and args.screenshots:
            from .screenshot import capture
            capture(sim.output / 'final_comparison.png', owner_pid=sim.gui_process.pid)
        overlay.close()
        return execution
