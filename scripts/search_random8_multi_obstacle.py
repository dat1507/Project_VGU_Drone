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

def max_3d_deviation(path,start,goal):
    p=np.asarray(path,float);a=np.asarray(start,float);d=np.asarray(goal,float)-a
    t=np.clip(((p-a)@d)/(d@d),0,1)
    return float(np.linalg.norm(p-(a+t[:,None]*d),axis=1).max())

BOUNDS=[-9.15,-7.15,1.8,9.15,7.15,3.2];RADIUS=.6;MARGIN=.25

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
    a=p.parse_args();analyze(load_sdf(a.world),a.output,a.seed,a.pair_trials,a.max_scenarios)
if __name__=='__main__':main()
