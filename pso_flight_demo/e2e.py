"""Reproducible planning, simulation orchestration and CLI for arbitrary ENU A/B."""
import argparse
import csv
from dataclasses import asdict
from datetime import datetime, timezone
import importlib.util
import json
import math
import os
from pathlib import Path
import platform
import shutil
import socket
import sys
import subprocess
import time
import uuid
import numpy as np
from .geometry import FlightEnvironment, inset_environment, vector
from .path_simplify import simplify_path
from .planner import PlannerConfig, run, spline_polyline
from .sdf_world import load_sdf

ROOT=Path(__file__).resolve().parents[1]
WAREHOUSE=ROOT/'simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf'


def write_json(path, data):
    Path(path).write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')


def argument_value(value):
    """Preserve invalid numeric inputs as text so failure diagnostics can save."""
    if isinstance(value,Path):return str(value)
    if isinstance(value,float) and not math.isfinite(value):return str(value)
    if isinstance(value,(list,tuple)):return [argument_value(v) for v in value]
    return value


def length(path):return float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum())


def certificate(path,env):
    point_env=FlightEnvironment(env.boxes,env.lower,env.upper,0,0)
    from .path_overlay import segments_in_collision
    return dict(collision=bool(point_env.collision_mask(path)[0]),
                safety_inflated_collision=bool(env.collision_mask(path)[0]),
                collision_segments=segments_in_collision(path,env),
                segments_checked=len(path)-1,length_m=length(path))


def select_path(raw,smooth,raw_safe,smooth_safe,choice,allow_collisions=False,simplified=None,simplified_safe=False):
    if choice in ('raw','smoothed','simplified'):chosen=choice
    else:chosen='smoothed' if smooth_safe else 'raw'
    if chosen=='simplified' and simplified is None:raise ValueError('simplified route unavailable')
    safe={'raw':raw_safe,'smoothed':smooth_safe,'simplified':simplified_safe}[chosen]
    if not safe and not allow_collisions:raise ValueError(f'{chosen} route infeasible; inspect collision reports, or use --allow-collisions for replay')
    return chosen, {'raw':raw,'smoothed':smooth,'simplified':simplified}[chosen]


PLANNER_NAMES={'standard':'baseline','enhanced':'enhanced','enhanced_clearance':'enhanced_clearance'}
EXTENSION_NOTE='enhanced_clearance: extension, not part of the thesis reproduction'


def algorithm_names(choice):
    """'both' stays the two reproduced algorithms; 'all' adds enhanced_clearance."""
    if choice=='both':return ['standard','enhanced']
    if choice=='all':return ['standard','enhanced','enhanced_clearance']
    return [choice]


def plan(args,out):
    world=load_sdf(args.world,args.resource_path)
    start,goal=vector(args.start),vector(args.goal)
    if np.linalg.norm(goal-start)<1e-9:raise ValueError('Start and goal must differ')
    env=world.environment(start,goal,args.radius,args.margin,args.bounds)
    # Planning volume: bounds shrunk by --bounds-inset (0 = env itself). Workers keep env's bounds.
    plan_env=inset_environment(env,getattr(args,'bounds_inset',0.0))
    endpoints={key:certificate([v,v],plan_env) for key,v in [('start',start),('goal',goal)]}
    if any(v['safety_inflated_collision'] for v in endpoints.values()) and not args.allow_collisions:
        bad=[key for key,value in endpoints.items() if value['safety_inflated_collision']]
        raise ValueError(f'{bad} intersects inflated obstacle or leaves planner bounds (radius={args.radius}, margin={args.margin})')
    if args.command=='demo' and args.mode in ('px4','auto','ardupilot'):
        try:validate_px4_scenario(world,env,start,goal,args)
        except ValueError as exc:
            if args.mode!='auto' or args.fallback!='replay' or args.allow_collisions:raise
            args.px4_scenario_error=str(exc)
            print(f'PX4 scenario unavailable: {exc}; explicit auto fallback permits safe replay',flush=True)
    config=PlannerConfig(swarm=args.swarm,iterations=args.iterations,n_waypoints=args.waypoints,jitter=args.jitter)
    clearance_config=None
    if 'enhanced_clearance' in algorithm_names(args.algorithms):
        clearance_config=PlannerConfig(swarm=args.swarm,iterations=args.iterations,n_waypoints=args.waypoints,
                                       jitter=args.jitter,d_safe=args.d_safe,clearance_weight=args.clearance_weight)
    write_json(out/'world.json',dict(name=world.name,source=world.source,sha256=world.sha256,
        obstacles=[asdict(b) for b in world.boxes],floor_z=world.floor_z,diagnostics=world.diagnostics,
        resource_sha256=world.resources,vehicle_names=world.vehicle_names))
    # Freeze source without changing it. Includes retain original resource paths in metadata.
    shutil.copyfile(world.source,out/'source.sdf')
    routes=[]
    for algorithm in algorithm_names(args.algorithms):
        used=clearance_config if algorithm=='enhanced_clearance' else config
        began=time.perf_counter()
        result=run(plan_env,start,goal,plan_env.lower,plan_env.upper,PLANNER_NAMES[algorithm],args.seed,used)
        elapsed=time.perf_counter()-began
        smooth=spline_polyline(result.path)
        d_floor=getattr(args,'d_safe',None) or 0.0
        simple=simplify_path(plan_env,result.path,d_floor=d_floor)
        raw_cert,smooth_cert,simple_cert=certificate(result.path,plan_env),certificate(smooth,plan_env),certificate(simple.path,plan_env)
        route=dict(algorithm=algorithm,parameters=asdict(used),seed=args.seed,
            coordinate_system='GAZEBO_WORLD_ENU',units='m',start=start.tolist(),goal=goal.tolist(),
            raw_waypoints=result.path.tolist(),smoothed_waypoints=smooth.tolist(),
            raw=raw_cert,smoothed=smooth_cert,endpoint_validation=endpoints,
            simplified_waypoints=simple.path.tolist(),simplified=simple_cert,
            simplification=dict(changed=simple.changed,original_waypoints=simple.original_waypoints,reason=simple.reason,
                                d_floor_m=d_floor,method='certified greedy line-of-sight (path_simplify.py)'),
            planning_time_s=elapsed,fitness=result.fitness,fitness_evaluations=result.fitness_evaluations,
            convergence_history=result.best_history.tolist(),bounds=[env.lower.tolist(),env.upper.tolist()],
            planning_bounds=[plan_env.lower.tolist(),plan_env.upper.tolist()],bounds_inset_m=float(getattr(args,'bounds_inset',0.0)),
            radius_m=args.radius,margin_m=args.margin,sdf_sha256=world.sha256,
            selected_path=None,feasible=False,execution=dict(mode=None,success=False,status='NOT_EXECUTED'))
        if algorithm=='enhanced_clearance':route['note']=EXTENSION_NOTE
        try:
            choice,path=select_path(result.path,smooth,not raw_cert['safety_inflated_collision'],
                                  not smooth_cert['safety_inflated_collision'],args.path,args.allow_collisions,
                                  simple.path,not simple_cert['safety_inflated_collision'])
            route.update(selected_path=choice,selected_waypoints=path.tolist(),
                         feasible=not route[choice]['safety_inflated_collision'])
        except ValueError as exc:
            route['selection_error']=str(exc)
            print(f'{algorithm}: rejected {args.path} selection: {exc}. Inspect plan --preview --show-variants; '
                  'collision-tolerant animation requires --mode replay --allow-collisions.',flush=True)
        for name,points in [('raw',result.path),('smoothed',smooth),('simplified',simple.path)]:
            np.savetxt(out/f'{algorithm}_{name}.csv',points,delimiter=',',header='x_enu_m,y_enu_m,z_enu_m',comments='')
        if route['selected_path'] is not None:
            np.savetxt(out/f'{algorithm}_selected.csv',route['selected_waypoints'],delimiter=',',header='x_enu_m,y_enu_m,z_enu_m',comments='')
        write_json(out/f'{algorithm}.json',route)
        print(f'{algorithm}: raw={raw_cert["length_m"]:.3f} m inflated_collision={raw_cert["safety_inflated_collision"]}; '
              f'smoothed={smooth_cert["length_m"]:.3f} m inflated_collision={smooth_cert["safety_inflated_collision"]}; selected={route["selected_path"]}',flush=True)
        routes.append(route)
    return world,env,routes


def validate_px4_scenario(world,env,start,goal,args):
    if args.allow_collisions:raise ValueError('--allow-collisions is restricted to explicit --mode replay')
    if world.floor_z is None:raise ValueError('PX4 requires a supported horizontal floor for spawn/landing')
    placement=FlightEnvironment(world.boxes,[*env.lower[:2],world.floor_z-.5],env.upper,args.radius,args.margin)
    for label,p in [('spawn/takeoff',start),('goal/landing',goal)]:
        ground=[*p[:2],world.floor_z+.24]
        if placement.collision_mask([ground,p])[0]:raise ValueError(f'PX4 {label} column intersects inflated geometry/bounds')


def comparison(routes,out):
    rows=[]
    for r in routes:
        selected=r['selected_path'];e=r['execution']
        rows.append(dict(algorithm=r['algorithm'],selected_path=selected,
            planned_length_m=r[selected]['length_m'] if selected else None,
            raw_length_m=r['raw']['length_m'],smoothed_length_m=r['smoothed']['length_m'],
            raw_collision=r['raw']['safety_inflated_collision'],smoothed_collision=r['smoothed']['safety_inflated_collision'],
            waypoints=len(r.get('selected_waypoints',[])),planning_time_s=r['planning_time_s'],fitness=r['fitness'],
            measured_travel_m=e.get('actual_traveled_m'),goal_error_m=e.get('goal_error_m'),
            mode=e.get('mode'),status=e.get('status','COMPLETED' if e.get('success') else 'NOT_EXECUTED'),
            success=e.get('success',False)))
    write_json(out/'comparison.json',rows)
    with (out/'comparison.csv').open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    print('Algorithm  selected    planned/raw/smooth (m)      collision raw/smooth  points  time(s)  fitness  status',flush=True)
    for r in rows:
        print(f"{r['algorithm']:9} {str(r['selected_path']):10} {str(round(r['planned_length_m'],3) if r['planned_length_m'] is not None else None):>7}/"
              f"{r['raw_length_m']:.3f}/{r['smoothed_length_m']:.3f}  {r['raw_collision']}/{r['smoothed_collision']}  "
              f"{r['waypoints']}  {r['planning_time_s']:.3f}  {r['fitness']:.3f}  {r['status']}",flush=True)


def doctor():
    def command(args):
        try:
            r=subprocess.run(args,capture_output=True,text=True,timeout=5)
            return dict(exit_code=r.returncode,output=(r.stdout+r.stderr).strip()[:1200])
        except (OSError,subprocess.TimeoutExpired) as exc:return dict(error=str(exc))
    gui={}
    for key,path in [('x11','/tmp/.X11-unix/X'+os.environ.get('DISPLAY',':0').split(':')[-1].split('.')[0]),
                     ('wayland',os.environ.get('XDG_RUNTIME_DIR','')+'/'+os.environ.get('WAYLAND_DISPLAY',''))]:
        try:
            with socket.socket(socket.AF_UNIX) as s:s.connect(path)
            gui[key]='PASS'
        except OSError as exc:gui[key]=str(exc)
    return dict(python=platform.python_version(),project=str(ROOT),gazebo=command(['gz','sim','--version']),
        px4=command(['git','-C',os.environ.get('PSO_PX4_ROOT',str(Path.home()/'PX4-Autopilot')),'describe','--tags','--always']),
        ros_distro=os.environ.get('ROS_DISTRO'),ros_jazzy=Path('/opt/ros/jazzy').is_dir(),gui=gui,
        binaries={c:shutil.which(c) for c in ('gz','MicroXRCEAgent','ros2','xwininfo')},
        python_modules={m:importlib.util.find_spec(m) is not None for m in ('sdformat14','numpy','rclpy','px4_msgs')},
        note='Socket access does not establish rendered GUI or physical flight; see per-run evidence')


def parser():
    p=argparse.ArgumentParser(description=__doc__,epilog="Legacy commands remain available: geometry, capture, waypoint, follow, and plan --anchor.")
    sub=p.add_subparsers(dest='command',required=True)
    doc=sub.add_parser('doctor');doc.add_argument('--px4',action='store_true',help='Check the actual sourced ROS/PX4 worker runtime without starting simulation')
    doc.add_argument('--ardupilot',action='store_true',help='Check ArduPilot SITL binary, ardupilot_gazebo plugin and MAVLink worker imports without starting simulation')
    compare=sub.add_parser('compare');compare.add_argument('run',type=Path)
    inspect=sub.add_parser('inspect-world',help='Validate SDF/resources and report static geometry without launching simulation')
    inspect.add_argument('--world',type=Path,required=True)
    inspect.add_argument('--resource-path',action='append',default=[],type=Path)
    for name in ('plan','demo'):
        cmd=sub.add_parser(name)
        cmd.add_argument('--world',type=Path,required=True)
        cmd.add_argument('--start',nargs=3,type=float,required=True)
        cmd.add_argument('--goal',nargs=3,type=float,required=True)
        cmd.add_argument('--algorithms',choices=['standard','enhanced','both','enhanced_clearance','all'],default='both',
                         help="both = standard + enhanced (thesis reproduction); all adds enhanced_clearance (extension)")
        cmd.add_argument('--d-safe',type=float,help='enhanced_clearance only: desired clearance beyond radius+margin, m (>0)')
        cmd.add_argument('--clearance-weight',type=float,help='enhanced_clearance only: penalty weight per metre of clearance shortfall (>0)')
        cmd.add_argument('--path',choices=['raw','smoothed','auto','simplified'],default='auto',
                         help='simplified = certified line-of-sight shortcut of raw (O3a); auto unchanged (smoothed if safe, else raw)')
        cmd.add_argument('--seed',type=int,default=42)
        cmd.add_argument('--swarm',type=int,default=100)
        cmd.add_argument('--iterations',type=int,default=200)
        cmd.add_argument('--waypoints',type=int,default=15)
        cmd.add_argument('--jitter',type=float,default=2.5)
        cmd.add_argument('--radius',type=float,default=.6)
        cmd.add_argument('--margin',type=float,default=.25)
        cmd.add_argument('--bounds',nargs=6,type=float,metavar=('XMIN','YMIN','ZMIN','XMAX','YMAX','ZMAX'))
        cmd.add_argument('--bounds-inset',type=float,default=0.0,metavar='M',
                         help='Plan inside the vehicle-center bounds shrunk by M metres on every side; the flight worker keeps the original bounds (default 0 = unchanged)')
        cmd.add_argument('--resource-path',action='append',default=[],type=Path)
        cmd.add_argument('--allow-collisions',action='store_true',help='Permit unsafe output; executable only as replay')
        cmd.add_argument('--output',type=Path,help='New output directory; existing directories refused')
        cmd.add_argument('--show-paths',choices=['both','selected','standard','enhanced','enhanced_clearance','none'],default='both',help='Reference overlays; default both planned algorithms')
        cmd.add_argument('--show-waypoints',action=argparse.BooleanOptionalAction,default=True)
        cmd.add_argument('--show-actual-track',action=argparse.BooleanOptionalAction,default=False,help='White measured track; PX4 uses anchored estimator odometry')
        cmd.add_argument('--show-path-labels',action=argparse.BooleanOptionalAction,default=True)
        cmd.add_argument('--waypoint-indices',action=argparse.BooleanOptionalAction,default=False)
        cmd.add_argument('--show-variants',action='store_true',help='Also show nonselected raw/smoothed route as thin dashed segments')
        cmd.add_argument('--show-direct-reference',action='store_true',help='Amber dashed A-B visual only; never an execution route')
        cmd.add_argument('--camera-pose',nargs=6,type=float,metavar=('X','Y','Z','ROLL','PITCH','YAW'),help='Optional Gazebo GUI camera world pose, metres/radians')
        cmd.add_argument('--preview-seconds',type=float,default=5.,help='Display complete paths before movement; seconds, no arming during preview')
        cmd.add_argument('--final-hold',type=float,default=2.,help='Keep comparison visible after movement')
        cmd.add_argument('--markers',action='store_true',help='Legacy alias for --show-paths both --show-waypoints')
        cmd.add_argument('--screenshots',action='store_true',help='Capture owned Gazebo window including before movement')
        if name=='plan':
            cmd.add_argument('--preview',action='store_true',help='Open GUI with planned routes only; never launch PX4')
            cmd.set_defaults(gui=True)
        if name=='demo':
            cmd.add_argument('--mode',choices=['replay','px4','auto','ardupilot'],default='replay')
            cmd.add_argument('--fallback',choices=['none','replay'],default='none')
            g=cmd.add_mutually_exclusive_group();g.add_argument('--gui',action='store_true');g.add_argument('--headless',action='store_true')
            cmd.add_argument('--speed',type=float,default=2.)
            cmd.add_argument('--fps',type=float,default=10.)
            cmd.add_argument('--hold',type=float,default=2.)
            cmd.add_argument('--px4-root',type=Path,default=Path(os.environ.get('PSO_PX4_ROOT',str(Path.home()/'PX4-Autopilot'))))
            cmd.add_argument('--px4-timeout',type=float,default=120.)
            cmd.add_argument('--ardupilot-root',type=Path,default=Path(os.environ.get('PSO_ARDUPILOT_ROOT',str(Path.home()/'ardupilot'))))
            cmd.add_argument('--ardupilot-gazebo-root',type=Path,default=Path(os.environ.get('PSO_ARDUPILOT_GAZEBO_ROOT',str(Path.home()/'ardupilot_gazebo'))))
            cmd.add_argument('--ardupilot-timeout',type=float,default=180.,help='ArduPilot SITL flight deadline, seconds (SITL only; not real-flight evidence)')
            cmd.add_argument('--follow',choices=['waypoint','carrot'],default='waypoint',help='ArduPilot route following: one target per waypoint, or a carrot sliding along the certified polyline (O3b)')
            cmd.add_argument('--carrot-speed',type=float,default=1.0,help='Carrot speed along the route, m/s (--follow carrot)')
            cmd.add_argument('--carrot-lead',type=float,default=1.5,help='Maximum carrot lead ahead of the vehicle projection, m (--follow carrot)')
    return p


def main(argv=None):
    cli=parser();args=cli.parse_args(argv)
    if args.command=='inspect-world':
        from .sdf_world import inspect_world
        report=inspect_world(args.world,args.resource_path)
        print(json.dumps(report,indent=2));return 0 if report['usable_for_replay'] else 2
    if args.command=='doctor':
        result=doctor()
        result.update(executable=sys.executable,virtualenv=os.environ.get('VIRTUAL_ENV'))
        if args.px4:
            from .px4_runtime import inspect_runtime
            result['px4_runtime']=inspect_runtime()
        if args.ardupilot:
            from .ardupilot_runtime import inspect_runtime as inspect_ardupilot
            result['ardupilot_runtime']=inspect_ardupilot()
            result['ready']=result['ardupilot_runtime']['ready']
        print(json.dumps(result,indent=2))
        if args.ardupilot and not result['ardupilot_runtime']['ready']:return 2
        return 2 if args.px4 and not result['px4_runtime']['ready'] else 0
    if args.command=='compare':
        for f in sorted(args.run.glob('*.json')):
            r=json.loads(f.read_text())
            if 'algorithm' in r:
                print(json.dumps({k:r[k] for k in ('algorithm','seed','planning_time_s','fitness','raw','smoothed','selected_path','feasible','execution')},indent=2))
        return 0
    if 'enhanced_clearance' in algorithm_names(args.algorithms):
        for flag in ('d_safe','clearance_weight'):
            value=getattr(args,flag)
            if value is None:cli.error(f'--algorithms {args.algorithms} requires --{flag.replace("_","-")}')
            if not math.isfinite(value) or value<=0:cli.error(f'--{flag.replace("_","-")} requires a finite positive value')
    if not math.isfinite(args.bounds_inset) or args.bounds_inset<0:cli.error('--bounds-inset requires a finite non-negative value, m')
    if args.markers:args.show_paths='both';args.show_waypoints=True
    for key in ('preview_seconds','final_hold','hold'):
        value=getattr(args,key,0.)
        if not math.isfinite(value) or value<0:cli.error(f'--{key.replace("_","-")} requires finite nonnegative seconds')
    for key in ('carrot_speed','carrot_lead'):
        value=getattr(args,key,1.)
        if not math.isfinite(value) or value<=0:cli.error(f'--{key.replace("_","-")} requires finite positive value')
    for key in ('speed','fps'):
        value=getattr(args,key,1.)
        if not math.isfinite(value) or value<=0:cli.error(f'--{key} requires finite positive value')
    out=(args.output or ROOT/'runs'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')+'_'+uuid.uuid4().hex[:8])).resolve()
    out.mkdir(parents=True,exist_ok=False)
    write_json(out/'arguments.json',{k:argument_value(v) for k,v in vars(args).items()})
    write_json(out/'doctor.json',doctor())
    print(f'OUTPUT={out}',flush=True)
    try:
        if args.command=='demo':args.resource_path.append(args.px4_root/'Tools/simulation/gz/models')
        if args.command=='demo' and args.mode=='ardupilot':
            os.environ['PSO_ARDUPILOT_ROOT']=str(args.ardupilot_root.resolve())
            os.environ['PSO_ARDUPILOT_GAZEBO_ROOT']=str(args.ardupilot_gazebo_root.resolve())
        world,env,routes=plan(args,out)
        comparison(routes,out)
        from .path_overlay import preview,view_points
        if args.command=='plan' and args.preview:
            from .gazebo_runner import GazeboSession
            with GazeboSession(args.world,out/'preview',gui=True,view_path=view_points(routes,args.show_variants),resource_paths=args.resource_path,camera_pose=args.camera_pose) as sim:
                overlay=preview(sim,args,routes,env)
                overlay.close()
        if args.command=='demo':
            from .gazebo_runner import GazeboSession
            from .screenshot import capture
            for route in routes:
                algorithm=route['algorithm']
                if route['selected_path'] is None:continue
                if args.mode in ('px4','auto'):
                    try:
                        if not route['feasible']:raise ValueError('PX4 refuses geometrically infeasible route')
                        if getattr(args,'px4_scenario_error',None):raise ValueError(args.px4_scenario_error)
                        from .px4_adapter import execute
                        route['execution']=execute(args,world,env,route,out/algorithm/'px4',routes=routes)
                    except Exception as exc:
                        route['execution']=dict(mode='px4',success=False,error=f'{type(exc).__name__}: {exc}')
                    route['px4_attempt']=dict(route['execution'])
                    write_json(out/f'{algorithm}.json',route)
                elif args.mode=='ardupilot':
                    try:
                        if not route['feasible']:raise ValueError('ArduPilot SITL refuses geometrically infeasible route')
                        from .ardupilot_adapter import execute as execute_ardupilot
                        route['execution']=execute_ardupilot(args,world,env,route,out/algorithm/'ardupilot',routes=routes)
                    except Exception as exc:
                        route['execution']=dict(mode='ardupilot',firmware='ArduPilot SITL',success=False,error=f'{type(exc).__name__}: {exc}')
                    route['ardupilot_attempt']=dict(route['execution'])
                    write_json(out/f'{algorithm}.json',route)
                if args.mode=='replay' or (args.mode=='auto' and not route['execution']['success'] and args.fallback=='replay'):
                    try:
                        with GazeboSession(args.world,out/algorithm/'replay',gui=args.gui,view_path=view_points(routes,args.show_variants),resource_paths=args.resource_path,camera_pose=args.camera_pose) as sim:
                            overlay=preview(sim,args,routes,env,algorithm)
                            route['execution']=sim.replay(route['selected_waypoints'],algorithm,args.speed,args.fps,args.hold,
                                                         (lambda path:capture(path,owner_pid=sim.gui_process.pid)) if args.screenshots and args.gui else None)
                            time.sleep(args.final_hold)
                            if args.screenshots and args.gui:capture(sim.output/'final_comparison.png',owner_pid=sim.gui_process.pid)
                            overlay.close()
                    except Exception as exc:
                        route['execution']=dict(mode='replay',success=False,error=f'{type(exc).__name__}: {exc}')
                write_json(out/f'{algorithm}.json',route)
                execution=route['execution']
                print(f"[{algorithm}] {'PASS' if execution['success'] else 'FAIL'} mode={execution['mode']} "
                      f"status={execution.get('status','')} error={execution.get('error')}",flush=True)
                print(f"[{algorithm}] Evidence: {out/algorithm}",flush=True)
        comparison(routes,out)
        okay=all(r['selected_path'] is not None and (args.command=='plan' or r['execution']['success']) for r in routes)
        write_json(out/'summary.json',dict(success=okay,command=args.command,algorithms=[dict(algorithm=r['algorithm'],feasible=r['feasible'],execution=r['execution']) for r in routes]))
        print(f"{'PASS' if okay else 'FAIL'}: {args.command}; summary={out/'summary.json'}",flush=True)
        return 0 if okay else 2
    except Exception as exc:
        write_json(out/'failure.json',dict(success=False,error=f'{type(exc).__name__}: {exc}'))
        print(f'FAILED: {exc}',flush=True);return 2
