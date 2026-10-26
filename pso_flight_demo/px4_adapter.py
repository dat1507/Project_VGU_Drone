"""SITL-only adapter: owned Gazebo, isolated DDS, owned PX4, no serial devices."""
import json
import os
from pathlib import Path
import random
import socket
import subprocess
import time
import xml.etree.ElementTree as ET
from .gazebo_runner import GazeboSession, PX4_ROOT
from .e2e import write_json
from .px4_runtime import inspect_runtime, runtime_environment, worker_command


def simulation_world(source,output,vehicle_names):
    tree=ET.parse(source);world=tree.getroot().find('world')
    for element in list(world):
        if element.tag in ('include','model') and (element.get('name') or element.findtext('name')) in vehicle_names:
            world.remove(element)
    required={'Physics':'physics','UserCommands':'user-commands','SceneBroadcaster':'scene-broadcaster',
              'Imu':'imu','AirPressure':'air-pressure','Magnetometer':'magnetometer','NavSat':'navsat'}
    present={p.get('name','').split('::')[-1] for p in world.findall('plugin')}
    for name,file in required.items():
        if name not in present:ET.SubElement(world,'plugin',name='gz::sim::systems::'+name,filename=f'gz-sim-{file}-system')
    if world.find('spherical_coordinates') is None:
        sc=ET.SubElement(world,'spherical_coordinates')
        for name,value in dict(surface_model='EARTH_WGS84',world_frame_orientation='ENU',latitude_deg='47.397971',longitude_deg='8.546164',elevation='0',heading_deg='0').items():
            ET.SubElement(sc,name).text=value
    target=output/'sitl_world.sdf';tree.write(target,encoding='unicode');return target


def execute(args,world,environment,route,output,routes=None):
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    if args.allow_collisions:raise ValueError('Collision-tolerant option is restricted to replay')
    if world.floor_z is None:raise ValueError('PX4 spawning requires a supported horizontal floor')
    check=inspect_runtime()
    write_json(output/'runtime.json',check)
    (output/'preflight.log').write_text(check.get('stdout','')+check.get('stderr',''))
    if not check['ready']:
        raise RuntimeError(f"PX4 child runtime unavailable: {check.get('error')}; inspect {output/'runtime.json'}")
    runtime_settings=runtime_environment()
    print(f"[{route['algorithm']}] PX4 runtime {check['executable']}; dependencies PASS",flush=True)
    px4_root=args.px4_root.resolve()
    derived=simulation_world(args.world,output,world.vehicle_names)
    instance=random.SystemRandom().randint(40,99)
    domain=random.SystemRandom().randint(100,190)
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    runtime=output/'rootfs';runtime.mkdir()
    config=dict(algorithm=route['algorithm'],route=route['selected_waypoints'],world=world.name,model='pso_x500',
        namespace='pso_sitl',instance=instance,domain=domain,port=port,timeout=args.px4_timeout,
        output=str(output),floor_z=world.floor_z,bounds=route['bounds'],radius=args.radius,margin=args.margin,
        obstacles=[dict(name=b.name,lower=b.lower,upper=b.upper) for b in world.boxes])
    write_json(output/'flight_config.json',config)
    from .path_overlay import preview,view_points
    references=routes or [route]
    with GazeboSession(derived,output/'gazebo',gui=args.gui,px4_root=px4_root,view_path=view_points(references,args.show_variants),resource_paths=[Path(args.world).resolve().parent,*args.resource_path],camera_pose=getattr(args,'camera_pose',None)) as sim:
        # Keep replay/planning in the caller's venv; only flight subprocesses use ROS Python.
        _,native_env,_,_=runtime_settings
        sim.env.update({key:native_env[key] for key in ('PATH','PYTHONPATH') if key in native_env})
        for key in ('VIRTUAL_ENV','PYTHONHOME','__PYVENV_LAUNCHER__'):
            sim.env.pop(key,None)
        if 'PYTHONPATH' not in native_env:sim.env.pop('PYTHONPATH',None)
        sim.env['GZ_SIM_RESOURCE_PATH']+=os.pathsep+str(Path(args.world).resolve().parent)
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        spawn=[*route['start'][:2],world.floor_z+.24]
        from .geometry import FlightEnvironment
        placement=FlightEnvironment(world.boxes,[*environment.lower[:2],world.floor_z-.5],environment.upper,args.radius,args.margin)
        if placement.collision_mask([spawn,route['start']])[0]:raise ValueError('Spawn/takeoff column intersects inflated obstacles')
        # Every fresh Gazebo session receives BOTH references, before PX4 starts.
        overlay=preview(sim,args,references,environment,route['algorithm'])
        include=f'<sdf version="1.9"><include><uri>model://x500</uri><name>pso_x500</name><pose>{spawn[0]} {spawn[1]} {spawn[2]} 0 0 0</pose></include></sdf>'
        sim.request('create',EntityFactory(sdf=include,name='pso_x500',allow_renaming=False))
        from .sensor_witness import SensorWitness
        sim.sensor_witness=SensorWitness(sim)
        sim.sensor_witness.wait()
        sim.env.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',PX4_SYS_AUTOSTART='4001',
            PX4_SIM_MODEL='gz_x500',PX4_GZ_STANDALONE='1',PX4_GZ_WORLD=world.name,PX4_GZ_MODEL_NAME='pso_x500',
            PX4_UXRCE_DDS_NS='pso_sitl',PX4_UXRCE_DDS_PORT=str(port),HEADLESS='1',PX4_SIM_SPEED_FACTOR='1',
            PX4_GZ_MODELS=str(px4_root/'Tools/simulation/gz/models'),
            PX4_GZ_WORLDS=str(px4_root/'Tools/simulation/gz/worlds'),
            ROS_LOG_DIR=str(output/'ros_logs'))
        agent=sim.spawn_process(['MicroXRCEAgent','udp4','-p',str(port)],'xrce_agent.log')
        binary=px4_root/'build/px4_sitl_default/bin/px4'
        px4=sim.spawn_process([str(binary),'-i',str(instance),'-d','-w',str(runtime),str(px4_root/'build/px4_sitl_default/etc')], 'px4.log',cwd=runtime)
        config['px4_pid']=px4.pid;config['px4_binary']=str(binary)
        write_json(output/'flight_config.json',config)
        track=(output/'measured_track.jsonl').open('w+')
        sim.handles.append(track)
        worker=sim.spawn_process(worker_command(runtime_settings,output/'flight_config.json'),
                                 'offboard.log',cwd=Path(__file__).resolve().parents[1])
        console=(sim.output/'offboard.log').open()
        sim.handles.append(console)
        deadline=time.monotonic()+args.px4_timeout+70
        last_capture=time.monotonic()
        print(f"[{route['algorithm']}] PX4 PID={px4.pid}, DDS port={port}, domain={domain}; waiting for odometry",flush=True)
        while worker.poll() is None and time.monotonic()<deadline:
            if px4.poll() is not None:raise RuntimeError(f'PX4 exited with code {px4.returncode}; inspect {sim.output/"px4.log"}')
            if agent.poll() is not None:raise RuntimeError(f'DDS agent exited with code {agent.returncode}; inspect {sim.output/"xrce_agent.log"}')
            if args.gui and args.screenshots and time.monotonic()-last_capture>10:
                from .screenshot import capture
                try:capture(output/f"px4_{int(time.monotonic())}.png",owner_pid=sim.gui_process.pid)
                except Exception as exc:
                    with (output/"screenshot_errors.log").open("a") as file:file.write(str(exc)+"\n")
                last_capture=time.monotonic()
            for line in console.readlines():print(f"[{route['algorithm']}] {line.rstrip()}",flush=True)
            for line in track.readlines():
                sample=json.loads(line);overlay.track(sample['point'],source=sample['source'])
            time.sleep(.2)
        for line in console.readlines():print(f"[{route['algorithm']}] {line.rstrip()}",flush=True)
        console.close()
        if worker.poll() is None:raise TimeoutError('Offboard worker exceeded total deadline')
        result=output/'execution.json'
        if not result.exists():raise RuntimeError('Offboard worker produced no result; inspect offboard.log')
        execution=json.loads(result.read_text())
        execution['worker_exit_code']=worker.returncode
        execution['runtime']=str(output/'runtime.json')
        if worker.returncode!=0:
            execution['success']=False
            execution['error']=execution.get('error') or f'Offboard worker exited {worker.returncode}'
        sim.exit_reason='flight_completed' if execution['success'] else 'flight_failed: '+str(execution.get('error'))
        write_json(result,execution)
        time.sleep(args.final_hold)
        if args.gui and args.screenshots:
            from .screenshot import capture
            capture(sim.output/'final_comparison.png',owner_pid=sim.gui_process.pid)
        overlay.close()
        return execution
