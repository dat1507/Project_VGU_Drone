"""Bounded geometry-first A/B search; PSO equations and clearance stay fixed."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from pso_flight_demo.sdf_world import load_sdf
from pso_flight_demo.geometry import FlightEnvironment
from pso_flight_demo.planner import run,PlannerConfig,spline_polyline
from pso_flight_demo.research_geometry import establish_route
from pso_flight_demo.e2e import validate_px4_scenario
from types import SimpleNamespace


def minimum_aabb_clearance(path,boxes):
    """Exact Euclidean segment/AABB distance via piecewise quadratic minima."""
    best=float('inf')
    for a,b in zip(np.asarray(path,float),np.asarray(path,float)[1:]):
        delta=b-a
        for box in boxes:
            low,high=np.array(box.lower),np.array(box.upper)
            values=[0.,1.]
            for i in range(3):
                if abs(delta[i])>1e-12:
                    values += [float((bound-a[i])/delta[i]) for bound in [low[i],high[i]] if 0<(bound-a[i])/delta[i]<1]
            values=sorted(set(values))
            for left,right in zip(values,values[1:]):
                mid=a+delta*((left+right)/2);active=(mid<low)|(mid>high)
                bound=np.where(mid<low,low,high);offset=np.where(active,a-bound,0);slope=np.where(active,delta,0)
                denom=float(slope@slope);t=float(np.clip(-(offset@slope)/denom,left,right)) if denom>0 else left
                p=a+t*delta;distance=float(np.linalg.norm(np.maximum(np.maximum(low-p,p-high),0)))
                best=min(best,distance)
    return best


def detour(path,start,goal):
    p=np.asarray(path,float);a=np.asarray(start,float);d=np.asarray(goal,float)-a
    t=np.clip(((p[:,:2]-a[:2])@d[:2])/(d[:2]@d[:2]),0,1)
    return dict(length_m=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum()),
                max_xy_deviation_m=float(np.linalg.norm(p[:,:2]-(a[:2]+t[:,None]*d[:2]),axis=1).max()))


def search(world_path,output,max_candidates=64,distances=(4.,5.,6.,7.),waypoints=6,seed=42):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    world=load_sdf(world_path);bounds=[-9.15,-7.15,1.8,9.15,7.15,3.2]
    config=PlannerConfig(swarm=100,iterations=200,n_waypoints=waypoints,jitter=2.)
    centres=sorted([(np.linalg.norm((np.array(b.lower)+b.upper)[:2]/2),b.name,(np.array(b.lower)+b.upper)/2) for b in world.boxes],key=lambda x:x[0])
    candidates=[]
    for _,name,centre in centres:
        for angle in [0.,math.pi/6,-math.pi/6,math.pi/2]:
            for distance in distances:
                direction=np.array([math.cos(angle),math.sin(angle),0.])
                a=centre-distance*direction;b=centre+distance*direction;a[2]=b[2]=2.5
                candidates.append((name,a,b))
    records=[];winner=None
    for number,(target,a,b) in enumerate(candidates[:max_candidates]):
        record=dict(candidate=number,target_obstacle=target,start=a.tolist(),goal=b.tolist())
        env=world.environment(a,b,.6,.25,bounds)
        if env.collision_mask([[a,a],[b,b]]).any():record['result']='REJECT_ENDPOINT';records.append(record);continue
        hits=[box.name for box in world.boxes if FlightEnvironment([box],env.lower,env.upper,.6,.25).collision_mask([a,b])[0]]
        record['blocking_obstacles']=hits;record['straight_distance_m']=float(np.linalg.norm(b-a))
        if not 1<=len(hits)<=2:record['result']='REJECT_BLOCKER_COUNT';records.append(record);continue
        if minimum_aabb_clearance([a,b],world.boxes)>.1:record['result']='REJECT_ONLY_GRAZES_BUFFER';records.append(record);continue
        try:validate_px4_scenario(world,env,a,b,SimpleNamespace(radius=.6,margin=.25,allow_collisions=False))
        except ValueError as exc:record.update(result='REJECT_SPAWN_LANDING',reason=str(exc));records.append(record);continue
        record['geometric_witness']=establish_route(env,a,b)
        if record['geometric_witness']['status']!='ESTABLISHED':record['result']='NO_ROUTE_ESTABLISHED';records.append(record);continue
        results={}
        for name,algorithm in [('standard','baseline'),('enhanced','enhanced')]:
            began=time.perf_counter();r=run(env,a,b,env.lower,env.upper,algorithm,seed,config)
            runtime=time.perf_counter()-began;smooth=spline_polyline(r.path)
            result=dict(raw_waypoints=r.path.tolist(),smoothed_waypoints=smooth.tolist(),
                raw_unsafe=bool(env.collision_mask(r.path)[0]),smoothed_unsafe=bool(env.collision_mask(smooth)[0]),
                planning_time_s=runtime,fitness=r.fitness,raw_min_aabb_clearance_m=minimum_aabb_clearance(r.path,world.boxes),
                raw=detour(r.path,a,b),smoothed=detour(smooth,a,b))
            result['raw']['detour_m']=result['raw']['length_m']-record['straight_distance_m']
            results[name]=result
        record['algorithms']=results
        accepted=all(not r['raw_unsafe'] and r['raw']['max_xy_deviation_m']>=1.25 and r['raw']['detour_m']>=.75
                     and r['raw']['length_m']<=1.8*record['straight_distance_m'] and r['raw_min_aabb_clearance_m']>=.92
                     and np.all(np.asarray(r['raw_waypoints'])[:,:2] > env.lower[:2]+.4)
                     and np.all(np.asarray(r['raw_waypoints'])[:,:2] < env.upper[:2]-.4) for r in results.values())
        record['result']='ACCEPT' if accepted else 'REJECT_PSO_OR_DETOUR_OR_EXTRA_TRACKING_BUFFER'
        records.append(record)
        (output/f'candidate_{number:02d}.json').write_text(json.dumps(record,indent=2)+'\n')
        print(number,record['result'],[(k,round(r['raw']['length_m'],2),r['raw_unsafe'],round(r['raw_min_aabb_clearance_m'],3)) for k,r in results.items()],flush=True)
        if accepted:
            winner=dict(world=str(world_path),world_sha256=world.sha256,bounds=bounds,
                seed=seed,planning_budget=asdict(config),path='raw',radius_m=.6,margin_m=.25,
                criteria=dict(direct_blockers=[1,2],direct_physical_aabb_clearance_max_m=.1,min_xy_deviation_m=1.25,min_detour_m=.75,
                              extra_selection_buffer_min_aabb_m=.92,min_xy_search_boundary_inset_m=.4,not_a_replacement_for_collision_checks=True),**record)
            (output/'selected_scenario.json').write_text(json.dumps(winner,indent=2)+'\n');break
    (output/'candidate_search.json').write_text(json.dumps(dict(max_candidates=max_candidates,half_distances=list(distances),tested=len(records),accepted=winner is not None,candidates=records),indent=2)+'\n')
    return winner


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--world',type=Path,default=ROOT/'worlds/research/random_8_obstacles.sdf')
    p.add_argument('--output',type=Path,required=True);p.add_argument('--max-candidates',type=int,default=64)
    p.add_argument('--waypoints',type=int,default=6);p.add_argument('--seed',type=int,default=42)
    p.add_argument('--half-distances',type=float,nargs='+',default=[4,5,6,7])
    a=p.parse_args();winner=search(a.world,a.output,a.max_candidates,a.half_distances,a.waypoints,a.seed)
    print('SELECTED',None if winner is None else [winner['start'],winner['goal']]);return 0 if winner else 2


if __name__=='__main__':raise SystemExit(main())
