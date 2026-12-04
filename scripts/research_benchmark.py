"""Manifest-driven benchmark. Existing planner/flight CLI remains authoritative.

The independent A* witness never initializes PSO. Failure outputs are retained;
there are no automatic parameter changes, collision overrides or Replay fallbacks.
"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from pso_flight_demo.sdf_world import load_sdf,inspect_world
from pso_flight_demo.research_geometry import establish_route
from pso_flight_demo.e2e import validate_px4_scenario
from pso_flight_demo.planner import PlannerConfig,run
from types import SimpleNamespace

MANIFEST=ROOT/'config/research_worlds.json'


def load_manifest(path=MANIFEST):
    data=json.loads(Path(path).read_text())
    if [w['id'] for w in data['worlds']]!=['warehouse','obstacle','random8']:raise ValueError('Active suite must contain warehouse, obstacle and random8; Dense/Sparse are legacy only')
    return data


def argv(data,world,scenario,algorithm,mode,output,seed=None,gui=True,d_safe=None,clearance_weight=None,path=None,
         follow=None,carrot_speed=None,carrot_lead=None,bounds_inset=None):
    budget=scenario.get('planning_budget',data['planning_budget']);safety=world['safety']
    command=[sys.executable,'-m','pso_flight_demo','plan' if mode=='plan' else 'demo',
        '--world',str(ROOT/world['sdf']),'--start',*map(str,scenario['start']),'--goal',*map(str,scenario['goal']),
        '--algorithms',algorithm,'--path',scenario['path'] if path is None else path,'--jitter',str(scenario['jitter']),
        '--seed',str(scenario['seed'] if seed is None else seed),'--swarm',str(budget['swarm']),
        '--iterations',str(budget['iterations']),'--waypoints',str(budget['internal_waypoints']),
        '--radius',str(safety['radius_m']),'--margin',str(safety['margin_m']),'--output',str(output)]
    if scenario.get('bounds'):command+=['--bounds',*map(str,scenario['bounds'])]
    if d_safe is not None:command+=['--d-safe',str(d_safe)]
    if clearance_weight is not None:command+=['--clearance-weight',str(clearance_weight)]
    if bounds_inset is not None:command+=['--bounds-inset',str(bounds_inset)]
    if scenario.get('show_direct_reference'):command+=['--show-direct-reference']
    if scenario.get('camera_pose'):command+=['--camera-pose',*map(str,scenario['camera_pose'])]
    if mode!='plan':
        command+=['--mode',mode,'--gui' if gui else '--headless','--screenshots','--show-paths','both',
            '--show-waypoints','--waypoint-indices','--show-actual-track','--preview-seconds','3','--final-hold','2']
        if mode=='replay':command+=['--show-variants','--speed','4','--hold','0']
        elif mode=='ardupilot':
            command+=['--ardupilot-timeout','180']
            if follow is not None:command+=['--follow',follow]
            if carrot_speed is not None:command+=['--carrot-speed',str(carrot_speed)]
            if carrot_lead is not None:command+=['--carrot-lead',str(carrot_lead)]
        else:command+=['--px4-timeout','180']
    return command


def witness(world,scenario,output):
    loaded=load_sdf(ROOT/world['sdf']);s=world['safety']
    env=loaded.environment(scenario['start'],scenario['goal'],s['radius_m'],s['margin_m'],scenario.get('bounds'))
    report=establish_route(env,scenario['start'],scenario['goal'])
    try:
        validate_px4_scenario(loaded,env,scenario['start'],scenario['goal'],
            SimpleNamespace(radius=s['radius_m'],margin=s['margin_m'],allow_collisions=False))
        report['px4_spawn_landing_geometry']='CLEAR'
    except ValueError as exc:report['px4_spawn_landing_geometry']='BLOCKED: '+str(exc)
    output.write_text(json.dumps(report,indent=2)+'\n');return report


def px4_candidate_preflight(world_cfg,scenario):
    """Allow an explicitly run nonbaseline SITL only after rechecking both raw paths."""
    if scenario.get('path')!='raw':
        raise ValueError('Nonbaseline PX4 candidate must explicitly select raw paths')
    loaded=load_sdf(ROOT/world_cfg['sdf']);safety=world_cfg['safety']
    env=loaded.environment(scenario['start'],scenario['goal'],safety['radius_m'],safety['margin_m'],scenario.get('bounds'))
    validate_px4_scenario(loaded,env,scenario['start'],scenario['goal'],
        SimpleNamespace(radius=safety['radius_m'],margin=safety['margin_m'],allow_collisions=False))
    budget=scenario.get('planning_budget',{})
    cfg=PlannerConfig(swarm=budget.get('swarm',100),iterations=budget.get('iterations',200),
        n_waypoints=budget.get('internal_waypoints',15),jitter=scenario['jitter'])
    results={}
    for name,algorithm in [('standard','baseline'),('enhanced','enhanced')]:
        plan=run(env,scenario['start'],scenario['goal'],env.lower,env.upper,algorithm,scenario['seed'],cfg)
        if env.collision_mask(plan.path)[0]:
            raise ValueError(f'{name} raw PSO route is not collision-free; PX4 candidate refused')
        results[name]=dict(raw_waypoints=plan.path.tolist(),fitness=plan.fitness)
    return results


def needs_candidate_preflight(mode,action,scenario_name):
    """Nonbaseline SITL flights (PX4 or ArduPilot) recheck both raw paths first."""
    return mode in ('px4','ardupilot') and action in ('demo','suite') and scenario_name!='baseline'


def execute(command,root,tag,metadata):
    output=root/tag;log=root/(tag+'.log')
    if output.exists() or log.exists():raise FileExistsError('Choose a new output root/label; evidence already exists: '+tag)
    print('START',tag,flush=True)
    with log.open('x') as file:process=subprocess.run(command(output),cwd=ROOT,stdout=file,stderr=subprocess.STDOUT)
    report=dict(test=tag,**metadata,command=command(output),output=str(output),log=str(log),exit_code=process.returncode,
                status='PASS' if process.returncode==0 else 'FAIL')
    print(report['status'],tag,flush=True);return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['inspect','check','plan','demo','suite'])
    parser.add_argument('--manifest',type=Path,default=MANIFEST)
    parser.add_argument('--world',choices=['all','warehouse','obstacle','random8'],default='all')
    parser.add_argument('--scenario',choices=['all','baseline','challenging','stress','multi_obstacle','cylinders_avoidance'],default='all')
    parser.add_argument('--mode',choices=['replay','px4','ardupilot'],default='replay')
    parser.add_argument('--algorithms',choices=['standard','enhanced','both','enhanced_clearance','all'],default='both',
                        help='both = standard + enhanced; all adds enhanced_clearance (extension, not thesis reproduction)')
    parser.add_argument('--d-safe',type=float);parser.add_argument('--clearance-weight',type=float)
    parser.add_argument('--path',choices=['raw','smoothed','auto','simplified'],default=None,help='Default: the scenario path')
    parser.add_argument('--follow',choices=['waypoint','carrot'],default=None,help='ArduPilot only; default: worker default (waypoint)')
    parser.add_argument('--carrot-speed',type=float);parser.add_argument('--carrot-lead',type=float)
    parser.add_argument('--bounds-inset',type=float,metavar='M',help='Plan inside scenario bounds shrunk by M m per side; flight worker keeps manifest bounds (default: not passed = 0)')
    parser.add_argument('--seeds',nargs='+',type=int,default=None,help='plan: default 42; demo: default the scenario seed')
    parser.add_argument('--random8-extra-seeds',nargs='*',type=int,default=[])
    parser.add_argument('--output-root',type=Path)
    parser.add_argument('--label',default='');parser.add_argument('--headless',action='store_true')
    args=parser.parse_args();data=load_manifest(args.manifest)
    if args.algorithms in ('enhanced_clearance','all'):
        missing=[f for f in ('d_safe','clearance_weight') if getattr(args,f) is None]
        if missing:parser.error(f'--algorithms {args.algorithms} requires '+' and '.join('--'+m.replace('_','-') for m in missing))
    worlds=[w for w in data['worlds'] if args.world in ('all',w['id'])]
    if args.action=='inspect':
        reports={w['id']:inspect_world(ROOT/w['sdf']) for w in worlds}
        print(json.dumps(reports,indent=2));return 0 if all(r['usable_for_replay'] for r in reports.values()) else 2
    if args.output_root is None:parser.error('--output-root is required to preserve evidence')
    root=args.output_root.resolve();root.mkdir(parents=True,exist_ok=True)
    prefix=args.action+('_'+args.mode if args.action in ('demo','suite') else '')+('_'+args.label if args.label else '')
    index=root/(prefix+'_index.json')
    if index.exists():raise FileExistsError('Use a new --label/output root: '+str(index))
    records=[]
    for world in worlds:
        names=['baseline'] if args.action=='suite' else [s for s in world['scenarios'] if args.scenario in ('all',s)]
        for name in names:
            scenario=world['scenarios'][name]
            if needs_candidate_preflight(args.mode,args.action,name):
                try:
                    route_check=px4_candidate_preflight(world,scenario)
                    print(f'PX4 candidate preflight PASS: both selected raw PSO paths clear for {world["id"]}/{name}',flush=True)
                except (ValueError,RuntimeError) as exc:
                    parser.error(f'PX4 candidate preflight failed: {exc}')
            context=json.dumps(dict(source_sha256=load_sdf(ROOT/world["sdf"]).sha256,scenario=scenario,safety=world["safety"]),sort_keys=True)
            key=hashlib.sha256(context.encode()).hexdigest()[:12]
            check_file=root/f'connectivity_{world["id"]}_{name}_{key}.json'
            if not check_file.exists():witness(world,scenario,check_file)
            if args.action=='check':
                records.append(dict(world=world['id'],scenario=name,evidence=str(check_file),**json.loads(check_file.read_text())))
                index.write_text(json.dumps(records,indent=2)+'\n');continue
            if args.action=='plan':seeds=args.seeds if args.seeds is not None else [42]
            elif args.action=='demo' and args.seeds is not None:seeds=args.seeds
            else:seeds=[scenario['seed']]
            if args.action=='plan' and world['id']=='random8':seeds=list(dict.fromkeys([*seeds,*args.random8_extra_seeds]))
            algorithms=['standard','enhanced','both'] if args.action=='suite' else [args.algorithms]
            for seed in seeds:
                for algorithm in algorithms:
                    tag=f'{prefix}_{world["id"]}_{name}_{algorithm}_seed{seed}'
                    mode='plan' if args.action=='plan' else args.mode
                    record=execute(lambda out:argv(data,world,scenario,algorithm,mode,out,seed,not args.headless,
                                                   args.d_safe,args.clearance_weight,args.path,
                                                   args.follow,args.carrot_speed,args.carrot_lead,args.bounds_inset),root,tag,
                        dict(world=world['id'],scenario=name,algorithms=algorithm,seed=seed,mode=mode,connectivity=str(check_file)))
                    records.append(record);index.write_text(json.dumps(records,indent=2)+'\n')
    return 0 if all(r.get('status') not in ('FAIL','NO_ROUTE_ESTABLISHED','BLOCKED_COLLISION') for r in records) else 2


if __name__=='__main__':raise SystemExit(main())
