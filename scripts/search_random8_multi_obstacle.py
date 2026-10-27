"""Bounded geometry-first search for a true multi-obstacle World-3 scenario.

Uses the installed world and unchanged planners. All attempted pairs, including
blocked endpoints, A* failures and PSO failures, are saved for research review.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from pso_flight_demo.sdf_world import load_sdf
from pso_flight_demo.geometry import FlightEnvironment
from pso_flight_demo.research_geometry import establish_route
from pso_flight_demo.planner import PlannerConfig,run,spline_polyline
from scripts.select_random8_demo import minimum_aabb_clearance,detour
from pso_flight_demo.e2e import validate_px4_scenario
from types import SimpleNamespace
import xml.etree.ElementTree as ET

def max_3d_deviation(path,start,goal):
    p=np.asarray(path,float);a=np.asarray(start,float);d=np.asarray(goal,float)-a
    t=np.clip(((p-a)@d)/(d@d),0,1)
    return float(np.linalg.norm(p-(a+t[:,None]*d),axis=1).max())

BOUNDS=[-9.15,-7.15,1.8,9.15,7.15,3.2];RADIUS=.6;MARGIN=.25


def cylinder_geometry(world):
    """Exact native vertical cylinders plus the unchanged planner's AABBs."""
    result=[]
    for model in ET.parse(world.source).getroot().findall('world/model'):
        cylinder=model.find('.//collision/geometry/cylinder')
        if cylinder is None:continue
        pose=list(map(float,model.findtext('pose').split()))
        if any(abs(x)>1e-10 for x in pose[3:5]):
            raise ValueError('Cylinder search requires vertical cylinders')
        box=next(b for b in world.boxes if b.name.startswith(model.get('name')+'::'))
        result.append(dict(name=box.name,pose_enu_rpy=pose,
            radius_m=float(cylinder.findtext('radius')),height_m=float(cylinder.findtext('length')),
            physical_aabb=[list(box.lower),list(box.upper)],
            inflated_aabb=[(np.array(box.lower)-.85).tolist(),(np.array(box.upper)+.85).tolist()],
            horizontal_expanded_radius_m=float(cylinder.findtext('radius'))+.85))
    return result


def cylinder_route_analysis(path,world,cylinders):
    """Proximity and local shortcut constraints, not optimizer causal attribution."""
    path=np.asarray(path,float);details={}
    for c in cylinders:
        box=next(b for b in world.boxes if b.name==c['name'])
        one=FlightEnvironment([box],BOUNDS[:3],BOUNDS[3:],RADIUS,MARGIN)
        distances=[minimum_aabb_clearance([a,b],[box]) for a,b in zip(path[:-1],path[1:])]
        details[c['name']]=dict(min_physical_aabb_clearance_m=min(distances),
            nearest_segment_index=int(np.argmin(distances)),
            removal_shortcut_blocked_at_waypoint_indices=[i for i in range(1,len(path)-1)
                if one.collision_mask([path[i-1],path[i+1]])[0]])
    return details


def minimum_aabb_linf_clearance(path,boxes):
    """Continuous L-infinity clearance: largest uniform AABB inflation before a hit.

    Euclidean distance alone can accept an inflated AABB corner intersection.
    This bisection uses the planner's full-segment collision test itself.
    """
    lo,hi=0.,1.
    while not FlightEnvironment(boxes,[-1e6]*3,[1e6]*3,0.,hi).collision_mask(path)[0]:
        hi*=2
        if hi>1e6:raise ValueError('No finite obstacle distance established')
    for _ in range(32):
        mid=(lo+hi)/2
        if FlightEnvironment(boxes,[-1e6]*3,[1e6]*3,0.,mid).collision_mask(path)[0]:hi=mid
        else:lo=mid
    return float(lo)


def analyze_cylinders(world,output,max_scenarios=24,planner_seeds=None,selection_clearance=.95,selection_aabb_padding=.85,planner_iterations=(200,),altitude=2.5,swarm=100):
    """Search opposite sides of the cluster, prioritizing four exact radial blockers.

    Endpoints have equal Z within every cylinder's physical height. Thus a 2D
    radius+0.85 intersection is also a genuine inflated finite-cylinder hit;
    AABB-only corner hits are separately identified. No optimization is seeded
    with the A* witness. All failed planner budgets remain in candidate JSONs.
    """
    if not np.isfinite(selection_clearance) or selection_clearance<RADIUS+MARGIN:
        raise ValueError('Selection clearance cannot weaken the 0.85 m collision clearance')
    if not np.isfinite(selection_aabb_padding) or selection_aabb_padding<RADIUS+MARGIN:
        raise ValueError('Selection AABB padding cannot weaken the 0.85 m collision inflation')
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    cylinders=cylinder_geometry(world)
    if not np.isfinite(altitude) or not BOUNDS[2]<=altitude<=BOUNDS[5]:
        raise ValueError('A/B altitude must lie within the declared flight bounds')
    if not all(c['pose_enu_rpy'][2]-c['height_m']/2<=altitude<=c['pose_enu_rpy'][2]+c['height_m']/2 for c in cylinders):
        raise ValueError('Radial direct-line analysis requires A/B inside every physical cylinder height')
    (output/'cylinder_geometry.json').write_text(json.dumps(dict(world=str(world.source),
        world_sha256=world.sha256,radius_m=RADIUS,margin_m=MARGIN,bounds=BOUNDS,cylinders=cylinders),indent=2)+'\n')
    candidates=[];endpoint_rejections=[]
    for sx,sy,gx,gy in itertools.product(np.arange(.5,5.51,.5),[-6.,-5.,-4.,-3.],np.arange(2.,8.51,.5),[6.8,7.]):
        a=np.array([sx,sy,altitude]);b=np.array([gx,gy,altitude]);env=world.environment(a,b,RADIUS,MARGIN,BOUNDS)
        try:validate_px4_scenario(world,env,a,b,SimpleNamespace(radius=RADIUS,margin=MARGIN,allow_collisions=False))
        except ValueError:
            endpoint_rejections.append(dict(start=a.tolist(),goal=b.tolist(),status='BLOCKED_ENDPOINT_COLUMN'));continue
        d=b[:2]-a[:2];radial={}
        for c in cylinders:
            centre=np.array(c['pose_enu_rpy'][:2]);t=np.clip((centre-a[:2])@d/(d@d),0,1)
            radial[c['name']]=float(np.linalg.norm(a[:2]+t*d-centre)-c['radius_m'])
        exact=[n for n,gap in radial.items() if gap<=.85]
        hits=[c['name'] for c in cylinders if FlightEnvironment(
            [next(box for box in world.boxes if box.name==c['name'])],env.lower,env.upper,RADIUS,MARGIN).collision_mask([a,b])[0]]
        if len(hits)<3:continue
        # Order by exact circular blockers first, then deeper penetration, then length.
        score=(-len(exact),max(radial[n] for n in exact),float(np.linalg.norm(b-a)))
        candidates.append((score,a,b,hits,exact,radial))
    candidates.sort(key=lambda x:x[0]);records=[]
    (output/'candidate_inventory.json').write_text(json.dumps(dict(endpoint_rejections=endpoint_rejections,
        candidates=[dict(start=a.tolist(),goal=b.tolist(),aabb_blockers=hits,circular_blockers=exact,
            direct_radial_surface_clearance_m=radial) for _,a,b,hits,exact,radial in candidates]),indent=2)+'\n')
    parameter_sets=[(3,2.,42),(4,3.,42),(6,3.,42),(8,3.,42),(4,4.,43),(6,4.,43),(8,4.,71),(12,4.,71)]
    if planner_seeds is not None:
        parameter_sets=[(wp,jitter,seed) for seed in planner_seeds for wp,jitter in [(4,3.),(3,3.),(4,2.5)]]
    for index,(_,a,b,hits,exact,radial) in enumerate(candidates[:max_scenarios]):
        env=world.environment(a,b,RADIUS,MARGIN,BOUNDS);distance=float(np.linalg.norm(b-a))
        rec=dict(candidate=index,start=a.tolist(),goal=b.tolist(),straight_distance_m=distance,
            direct_aabb_blockers=hits,direct_expanded_circular_blockers=exact,
            direct_radial_surface_clearance_m=radial,independent_astar=establish_route(env,a,b,resolution=.5),algorithms={})
        if rec['independent_astar']['status']!='ESTABLISHED':
            rec['status']='NO_ROUTE_ESTABLISHED'
        else:
            for wp,jitter,seed,iterations in [(*p,it) for p in parameter_sets for it in planner_iterations]:
                slot=f'w{wp}_j{jitter:g}_s{seed}'+(f'_i{iterations}' if iterations!=200 else '');results={}
                for name,alg in [('standard','baseline'),('enhanced','enhanced')]:
                    cfg=PlannerConfig(swarm=swarm,iterations=iterations,n_waypoints=wp,jitter=jitter)
                    started=time.perf_counter();plan=run(env,a,b,env.lower,env.upper,alg,seed,cfg)
                    elapsed=time.perf_counter()-started;smooth=spline_polyline(plan.path)
                    stats=detour(plan.path,a,b);stats.update(detour_m=stats['length_m']-distance,
                        max_3d_deviation_m=max_3d_deviation(plan.path,a,b))
                    results[name]=dict(raw_waypoints=plan.path.tolist(),smoothed_waypoints=smooth.tolist(),
                        raw_collision=bool(env.collision_mask(plan.path)[0]),smoothed_collision=bool(env.collision_mask(smooth)[0]),
                        raw=stats,smoothed=detour(smooth,a,b),fitness=plan.fitness,planning_time_s=elapsed,
                        min_physical_aabb_clearance_m=minimum_aabb_clearance(plan.path,world.boxes),
                        min_linf_aabb_clearance_m=minimum_aabb_linf_clearance(plan.path,world.boxes),
                        cylinder_analysis=cylinder_route_analysis(plan.path,world,cylinders))
                accepted=all(not r['raw_collision'] and r['min_physical_aabb_clearance_m']>=selection_clearance
                    and r['min_linf_aabb_clearance_m']>=selection_aabb_padding
                    and r['raw']['max_xy_deviation_m']>=1.25 and r['raw']['detour_m']>=1.
                    and r['raw']['length_m']<1.9*distance
                    and sum(c['min_physical_aabb_clearance_m']<2.5 for c in r['cylinder_analysis'].values())>=3
                    and np.all(np.array(r['raw_waypoints'])[1:-1,:2]>env.lower[:2]+.25)
                    and np.all(np.array(r['raw_waypoints'])[1:-1,:2]<env.upper[:2]-.25) for r in results.values())
                rec['algorithms'][slot]=dict(parameters=dict(seed=seed,jitter=jitter,swarm=swarm,iterations=iterations,internal_waypoints=wp),
                    both_routes_accept=accepted,**results)
                print('CYLINDER',index,slot,[(n,r['raw_collision'],round(r['raw']['length_m'],3),round(r['min_physical_aabb_clearance_m'],3)) for n,r in results.items()],flush=True)
                rec['status']='PSO_BOTH_ACCEPT' if accepted else 'REJECT_PSO_OR_VISUAL_OR_TRACKING_RESERVE'
                if accepted:rec['selected_parameter_set']=slot;break
        (output/f'candidate_{index:03d}.json').write_text(json.dumps(rec,indent=2)+'\n');records.append(rec)
        if rec['status']=='PSO_BOTH_ACCEPT':
            (output/'selected_scenario.json').write_text(json.dumps(dict(world=str(world.source),world_sha256=world.sha256,
                bounds=BOUNDS,radius_m=RADIUS,margin_m=MARGIN,**rec),indent=2)+'\n');break
    (output/'search_summary.json').write_text(json.dumps(dict(candidates_available=len(candidates),
        max_scenarios=max_scenarios,parameter_sets=parameter_sets,planner_iterations=list(planner_iterations),
        altitude_m=altitude,swarm=swarm,
        selection_min_physical_aabb_clearance_m=selection_clearance,selection_min_xy_deviation_m=1.25,
        selection_min_uniform_aabb_inflation_m=selection_aabb_padding,
        records=records,status=records[-1]['status'] if records else 'NO_CANDIDATES'),indent=2)+'\n')
    return records

def analyze(world,output,seed=71,pair_trials=20000,max_scenarios=24):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    env=world.environment([0,0,2.5],[1,1,2.5],RADIUS,MARGIN,BOUNDS)
    geometry=[]
    for b in world.boxes:
        low=np.asarray(b.lower);high=np.asarray(b.upper);inflate=RADIUS+MARGIN
        geometry.append(dict(name=b.name,aabb_lower_m=low.tolist(),aabb_upper_m=high.tolist(),
             inflated_aabb_lower_m=(low-inflate).tolist(),inflated_aabb_upper_m=(high+inflate).tolist(),
             centre_m=((low+high)/2).tolist(),size_m=(high-low).tolist()))
    (output/'obstacle_geometry.json').write_text(json.dumps(dict(world=str(world.source),sha256=world.sha256,
        safety=dict(radius_m=RADIUS,margin_m=MARGIN,inflation_m=RADIUS+MARGIN),obstacles=geometry),indent=2)+'\n')
    centres=[np.array([x,y,2.5]) for x in np.arange(-8,8.01,1.) for y in np.arange(-6,6.01,1.)]
    rng=np.random.default_rng(seed);records=[];unique={};geometric=0;ran=0
    trial_log=(output/'candidate_trials.jsonl').open('x',buffering=1)
    def save_record(item):
        records.append(item);trial_log.write(json.dumps(item,separators=(',',':'))+'\n')
    for trial in range(pair_trials):
        ia,ib=rng.integers(len(centres),size=2)
        if ia==ib:continue
        a,b=centres[ia],centres[ib]
        distance=float(np.linalg.norm(b-a))
        if distance<7:continue
        ran+=1
        rec=dict(trial=trial,start=a.tolist(),goal=b.tolist(),direct_distance_m=distance)
        if env.collision_mask([[a,a],[b,b]]).any():rec['status']='BLOCKED_ENDPOINT';save_record(rec);continue
        try:validate_px4_scenario(world,env,a,b,SimpleNamespace(radius=RADIUS,margin=MARGIN,allow_collisions=False))
        except ValueError as e:rec.update(status='BLOCKED_TAKEOFF_OR_LANDING',reason=str(e));save_record(rec);continue
        hits=[]
        for box in world.boxes:
            one=FlightEnvironment([box],env.lower,env.upper,RADIUS,MARGIN)
            if one.collision_mask([a,b])[0]:hits.append(box.name)
        rec['direct_blocking_obstacles']=hits
        if not 2<=len(hits)<=4:rec['status']='REJECT_BLOCKER_COUNT';save_record(rec);continue
        key=tuple(sorted((ia,ib)))
        if key in unique:rec['status']='DUPLICATE_PAIR';save_record(rec);continue
        unique[key]=True;geometric+=1
        rec['independent_astar']=establish_route(env,a,b,resolution=.5)
        if rec['independent_astar']['status']!='ESTABLISHED':rec['status']='NO_ROUTE_ESTABLISHED';save_record(rec);continue
        rec['status']='ASTAR_ESTABLISHED';save_record(rec)
        rec['algorithms']={}
        for wp,jitter,plan_seed in [(6,2.,42),(8,3.,42),(8,4.,43),(12,3.,43),(8,3.,71),(8,4.,71),(12,3.,71),(12,4.,71)]:
            cfg=PlannerConfig(swarm=100,iterations=200,n_waypoints=wp,jitter=jitter)
            slot=f'w{wp}_j{jitter:g}_s{plan_seed}';algo={}
            for name,alg in [('standard','baseline'),('enhanced','enhanced')]:
                t=time.perf_counter();p=run(env,a,b,env.lower,env.upper,alg,plan_seed,cfg);elapsed=time.perf_counter()-t
                try:smooth=spline_polyline(p.path);smooth_error=None
                except ValueError as e:smooth=p.path.copy();smooth_error=str(e)
                clearances=[minimum_aabb_clearance(p.path,[box]) for box in world.boxes]
                near={box.name:round(clearances[i],4) for i,box in enumerate(world.boxes) if clearances[i]<2.0}
                algo[name]=dict(raw_waypoints=p.path.tolist(),smoothed_waypoints=smooth.tolist(),
                  raw_collision=bool(env.collision_mask(p.path)[0]),smoothed_collision=bool(env.collision_mask(smooth)[0]),
                  fitness=p.fitness,planning_time_s=elapsed,raw_min_physical_aabb_clearance_m=min(clearances),
                  per_obstacle_clearance_m=dict(zip([box.name for box in world.boxes],clearances)),
                  path_obstacles_within_2m_of_physical_aabb=near,raw=detour(p.path,a,b),smoothed=detour(smooth,a,b))
                algo[name]['raw']['max_3d_deviation_m']=max_3d_deviation(p.path,a,b)
                algo[name]['smoothed']['max_3d_deviation_m']=max_3d_deviation(smooth,a,b)
                algo[name]['raw']['detour_m']=algo[name]['raw']['length_m']-distance
            rec['algorithms'][slot]=dict(parameters=dict(seed=plan_seed,swarm=100,iterations=200,internal_waypoints=wp,jitter=jitter),**algo)
            # Accept only both safe routes that pass near at least two of the
            # actual direct blockers; direct blockers remain separately labeled.
            good=[]
            for name in ('standard','enhanced'):
                v=algo[name];blocker_proximity=sum(v['per_obstacle_clearance_m'][x]<2.0 for x in hits)
                route=np.asarray(v['raw_waypoints'])
                interior=np.all(route[:,:2]>env.lower[:2]+.4) and np.all(route[:,:2]<env.upper[:2]-.4)
                good.append(interior and not v['raw_collision'] and v['raw']['max_3d_deviation_m']>=1.0
                    and v['raw']['detour_m']>=1.0 and v['raw']['length_m']<=1.8*distance
                    and v['raw_min_physical_aabb_clearance_m']>=RADIUS+MARGIN
                    and blocker_proximity>=2)
            rec['algorithms'][slot]['both_routes_accept']=all(good)
            if all(good):
                rec['status']='PSO_BOTH_ACCEPT';rec['selected_parameter_set']=slot
                (output/f'trial_{trial:05d}.json').write_text(json.dumps(rec,indent=2)+'\n')
                (output/'selected_scenario.json').write_text(json.dumps(dict(world=str(world.source),world_sha256=world.sha256,
                  safety=dict(radius_m=RADIUS,margin_m=MARGIN),bounds=BOUNDS,search_seed=seed,**rec),indent=2)+'\n')
                break
            rec['status']='PSO_FAILURE_OR_WEAK_MULTI_OBSTACLE_DETOUR'
        (output/f'trial_{trial:05d}.json').write_text(json.dumps(rec,indent=2)+'\n')
        if rec['status']=='PSO_BOTH_ACCEPT':break
        if geometric>=max_scenarios:break
        if trial%250==0:print('SEARCH',trial,'unique geometry',geometric,'records',len(records),'status',rec['status'],flush=True)
    summary=dict(world=str(world.source),world_sha256=world.sha256,search_seed=seed,pair_trials_limit=pair_trials,
      unique_geometrically_candidates=geometric,candidate_records=records,status=next((r['status'] for r in reversed(records) if r['status']=='PSO_BOTH_ACCEPT'),'EXHAUSTED'),
      geometry_file='obstacle_geometry.json')
    trial_log.close()
    (output/'search_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print('SUMMARY',summary['status'],'unique',geometric,'candidate_records',len(records),flush=True)
    return summary

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--world',type=Path,default=ROOT/'worlds/research/random_8_obstacles.sdf')
    p.add_argument('--output',required=True,type=Path);p.add_argument('--seed',type=int,default=71)
    p.add_argument('--pair-trials',type=int,default=20000);p.add_argument('--max-scenarios',type=int,default=24)
    p.add_argument('--target',choices=['multi','cylinders'],default='multi')
    p.add_argument('--planner-seeds',type=int,nargs='+',help='Bounded cylinder refinement: four/three-waypoint fair trials for each seed')
    p.add_argument('--selection-clearance',type=float,default=.95,help='Extra candidate selection reserve; collision inflation remains 0.85 m')
    p.add_argument('--selection-aabb-padding',type=float,default=.85,help='Additional uniform AABB reserve required of candidates; planner inflation stays 0.85 m')
    p.add_argument('--planner-iterations',type=int,nargs='+',default=[200],help='Equal iteration budgets for both algorithms in bounded cylinder trials')
    p.add_argument('--planner-swarm',type=int,default=100)
    p.add_argument('--altitude',type=float,default=2.5,help='Equal A/B altitude, restricted to the physical height of all four cylinders')
    a=p.parse_args()
    if a.target=='cylinders':
        records=analyze_cylinders(load_sdf(a.world),a.output,a.max_scenarios,a.planner_seeds,a.selection_clearance,a.selection_aabb_padding,a.planner_iterations,a.altitude,a.planner_swarm)
        return 0 if records and records[-1]['status']=='PSO_BOTH_ACCEPT' else 2
    analyze(load_sdf(a.world),a.output,a.seed,a.pair_trials,a.max_scenarios)
    return 0
if __name__=='__main__':raise SystemExit(main())
