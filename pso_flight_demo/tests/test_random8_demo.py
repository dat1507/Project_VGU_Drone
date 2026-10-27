"""World-3 geometry, blocked reference, true detour and generator regressions."""
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np

from scripts.generate_dense_random_world import generate,save
from scripts.prepare_external_worlds import canonical
from scripts.research_benchmark import load_manifest,argv,px4_candidate_preflight
from scripts.select_random8_demo import minimum_aabb_clearance,detour
from scripts.search_random8_multi_obstacle import max_3d_deviation,cylinder_geometry,cylinder_route_analysis,minimum_aabb_linf_clearance
from pso_flight_demo.sdf_world import load_sdf
from pso_flight_demo.planner import PlannerConfig,run
from pso_flight_demo.geometry import AABB
from pso_flight_demo.geometry import FlightEnvironment
from pso_flight_demo.research_geometry import establish_route
from pso_flight_demo.gazebo_runner import marker_sdf,GazeboSession
from pso_flight_demo.e2e import parser

ROOT=Path(__file__).resolve().parents[2]


class Random8Tests(unittest.TestCase):
    def test_reproducible_exactly_eight_matching_visual_and_collision_shapes(self):
        raw,meta=generate();again,_=generate();other,_=generate(seed=20261027)
        self.assertEqual(raw,again);self.assertNotEqual(raw,other)
        self.assertEqual(raw,(ROOT/'worlds/research/random_8_obstacles.sdf').read_bytes())
        self.assertEqual(len(meta['objects']),8)
        self.assertEqual(sorted(o['type'] for o in meta['objects']),['box']*4+['cylinder']*4)
        self.assertNotIn('protected_centre_corridor',meta)
        world=ET.fromstring(raw).find('world')
        self.assertFalse(world.findall('include'))
        for m in world.findall('model'):
            self.assertEqual(m.findtext('static'),'true')
            self.assertEqual(canonical(m.find('.//collision/geometry')),canonical(m.find('.//visual/geometry')))
        for o in meta['objects']:
            self.assertTrue(np.isfinite(o['position']+o['dimensions']+[o['yaw']]).all())
            self.assertTrue(all(v>0 for v in o['dimensions']))

    def test_old_dense_is_retained_and_exactly_regenerable(self):
        raw,_=generate(20261026,90,[24,20,8],[.7,6.8],.15,layout='dense')
        self.assertEqual(raw,(ROOT/'worlds/research/dense_random_world.sdf').read_bytes())

    def test_generation_never_overwrites_other_seed_or_configuration(self):
        with tempfile.TemporaryDirectory() as d:
            file=Path(d)/'world.sdf';a,meta=generate();save(file,a,meta);save(file,a,meta)
            b,other=generate(seed=20261027)
            with self.assertRaises(FileExistsError):save(file,b,other)
            self.assertEqual(file.read_bytes(),a)

    def test_central_suite_has_only_three_active_worlds_and_demo_budget_is_fair(self):
        data=load_manifest();self.assertEqual([w['id'] for w in data['worlds']],['warehouse','obstacle','random8'])
        w=data['worlds'][2];s=w['scenarios']['baseline']
        command=argv(data,w,s,'both','px4',Path('/tmp/example'))
        self.assertIn('--show-direct-reference',command)
        self.assertEqual(command[command.index('--waypoints')+1],'3')
        self.assertNotIn('--allow-collisions',command)

    def test_direct_line_is_blocked_and_both_original_pso_variants_really_detour(self):
        d=json.loads((ROOT/'config/random8_demo.json').read_text());world=load_sdf(ROOT/'worlds/research/random_8_obstacles.sdf')
        env=world.environment(d['start'],d['goal'],.6,.25,d['bounds'])
        self.assertTrue(env.collision_mask([d['start'],d['goal']])[0])
        for p in [d['start'],d['goal']]:self.assertFalse(env.collision_mask([p,p])[0])
        for name,algorithm in [('standard','baseline'),('enhanced','enhanced')]:
            result=run(env,d['start'],d['goal'],env.lower,env.upper,algorithm,d['seed'],PlannerConfig(**d['planning_budget']))
            self.assertFalse(env.collision_mask(result.path)[0])
            stats=detour(result.path,d['start'],d['goal'])
            self.assertGreater(stats['length_m']-d['straight_distance_m'],.75)
            self.assertGreater(stats['max_xy_deviation_m'],1.25)
            self.assertGreaterEqual(minimum_aabb_clearance(result.path,world.boxes),.92)
            self.assertAlmostEqual(stats['length_m'],d['results'][name]['raw']['length_m'],places=10)

    def test_multi_obstacle_scenario_hits_two_boxes_and_both_routes_detour_near_them(self):
        data=load_manifest();world_cfg=next(w for w in data['worlds'] if w['id']=='random8')
        s=world_cfg['scenarios']['multi_obstacle']
        world=load_sdf(ROOT/world_cfg['sdf'])
        env=world.environment(s['start'],s['goal'],.6,.25,s['bounds'])
        hits=[box.name for box in world.boxes
              if FlightEnvironment([box],env.lower,env.upper,.6,.25).collision_mask([s['start'],s['goal']])[0]]
        self.assertEqual(hits,s['direct_blocking_obstacles'])
        self.assertEqual(len(hits),2)
        self.assertFalse(env.collision_mask([[s['start'],s['start']],[s['goal'],s['goal']]]).any())
        witness=establish_route(env,s['start'],s['goal'],resolution=.5)
        self.assertEqual(witness['status'],'ESTABLISHED')
        self.assertFalse(env.collision_mask(witness['path'])[0])
        selected=json.loads((ROOT/s['evidence']['search']).read_text())
        record=selected['algorithms'][selected['selected_parameter_set']]
        cfg=s['planning_budget']
        planner=PlannerConfig(swarm=cfg['swarm'],iterations=cfg['iterations'],
                              n_waypoints=cfg['internal_waypoints'],jitter=s['jitter'])
        for name,algorithm in [('standard','baseline'),('enhanced','enhanced')]:
            expected=np.asarray(record[name]['raw_waypoints'])
            result=run(env,s['start'],s['goal'],env.lower,env.upper,algorithm,s['seed'],planner)
            np.testing.assert_allclose(result.path,expected,atol=1e-10)
            self.assertFalse(env.collision_mask(result.path)[0])
            self.assertGreaterEqual(minimum_aabb_clearance(result.path,world.boxes),.85)
            self.assertGreater(max_3d_deviation(result.path,s['start'],s['goal']),1.)
            self.assertGreaterEqual(sum(minimum_aabb_clearance(result.path,[b])<2.
                                        for b in world.boxes if b.name in hits),2)

    def test_multi_obstacle_px4_candidate_requires_both_raw_psos_and_clear_endpoints(self):
        data=load_manifest();w=next(x for x in data['worlds'] if x['id']=='random8')
        s=w['scenarios']['multi_obstacle'];result=px4_candidate_preflight(w,s)
        self.assertEqual(set(result),{'standard','enhanced'})
        for route in result.values():
            self.assertEqual(len(route['raw_waypoints']),10)
        bad=dict(s,path='smoothed')
        with self.assertRaisesRegex(ValueError,'explicitly select raw'):
            px4_candidate_preflight(w,bad)

    def test_cylinder_scenario_blocks_all_four_but_only_three_constrain_local_turns(self):
        data=load_manifest();w=next(x for x in data['worlds'] if x['id']=='random8')
        s=w['scenarios']['cylinders_avoidance'];world=load_sdf(ROOT/w['sdf'])
        env=world.environment(s['start'],s['goal'],.6,.25,s['bounds'])
        cylinders=cylinder_geometry(world);self.assertEqual(len(cylinders),4)
        a=np.array(s['start']);b=np.array(s['goal']);d=b[:2]-a[:2]
        for c in cylinders:
            centre=np.array(c['pose_enu_rpy'][:2]);t=np.clip((centre-a[:2])@d/(d@d),0,1)
            radial_gap=np.linalg.norm(a[:2]+t*d-centre)-c['radius_m']
            self.assertLess(radial_gap,.6)  # Even the vehicle radius, before the safety margin, is obstructed.
            box=next(box for box in world.boxes if box.name==c['name'])
            self.assertTrue(FlightEnvironment([box],env.lower,env.upper,.6,.25).collision_mask([a,b])[0])
        witness=establish_route(env,a,b,resolution=.5)
        self.assertEqual(witness['status'],'ESTABLISHED')
        self.assertFalse(env.collision_mask(witness['path'])[0])
        checked=px4_candidate_preflight(w,s)
        for route in checked.values():
            path=np.array(route['raw_waypoints'])
            self.assertFalse(env.collision_mask(path)[0])
            self.assertGreaterEqual(minimum_aabb_clearance(path,world.boxes),.95)
            stats=detour(path,a,b);self.assertGreater(stats['max_xy_deviation_m'],3.)
            self.assertGreater(stats['length_m']-np.linalg.norm(b-a),3.)
            analysis=cylinder_route_analysis(path,world,cylinders)
            constrained=[name for name,item in analysis.items() if item['removal_shortcut_blocked_at_waypoint_indices']]
            self.assertEqual(set(constrained),set(s['individually_local_shortcut_constraining_cylinders']))
            self.assertFalse(analysis[s['interior_cluster_cylinder']]['removal_shortcut_blocked_at_waypoint_indices'])

    def test_euclidean_clearance_does_not_certify_an_inflated_aabb_corner(self):
        box=AABB('corner',(-1,-1,-1),(1,1,1));path=[[1.7,1.7,0],[2.,2.,0]]
        self.assertGreater(minimum_aabb_clearance(path,[box]),.85)
        self.assertTrue(FlightEnvironment([box],[-5]*3,[5]*3,.6,.25).collision_mask(path)[0])
        self.assertAlmostEqual(minimum_aabb_linf_clearance(path,[box]),.7,places=8)
        self.assertFalse(FlightEnvironment([box],[-5]*3,[5]*3,.6,.25).collision_mask([[1.9,1.9,0],[2,2,0]])[0])

    def test_continuous_clearance_detects_segment_interior_not_just_waypoints(self):
        box=AABB('block',(-1,-1,-1),(1,1,1))
        self.assertAlmostEqual(minimum_aabb_clearance([[-3,0,0],[3,0,0]],[box]),0.)
        self.assertAlmostEqual(minimum_aabb_clearance([[-3,2,0],[3,2,0]],[box]),1.)

    def test_independent_astar_certifies_segments_around_a_blocked_reference(self):
        env=FlightEnvironment([AABB('wall',(-.5,-1,0),(.5,1,4))],[-4,-4,1],[4,4,3],.6,.25)
        start,goal=[-3,0,2],[3,0,2]
        self.assertTrue(env.collision_mask([start,goal])[0])
        result=establish_route(env,start,goal,resolution=.5)
        self.assertEqual(result['status'],'ESTABLISHED')
        self.assertFalse(env.collision_mask(result['path'])[0])
        self.assertGreater(result['length_m'],6.)
        self.assertEqual(establish_route(env,[0,0,2],goal)['status'],'BLOCKED_COLLISION')

    def test_direct_visual_is_dashed_and_has_no_physics_collision(self):
        d=json.loads((ROOT/'config/random8_demo.json').read_text())
        root=ET.fromstring(marker_sdf('direct',[d['start'],d['goal']],'1 .6 .04 1',dashed=True))
        self.assertFalse(root.findall('.//collision'));self.assertGreater(len(root.findall('.//visual')),5)
        args=parser().parse_args(['demo','--world','dummy.sdf','--start','0','0','2','--goal','3','2','2','--show-direct-reference','--camera-pose','0','-18','18','0','.72','1.57'])
        self.assertTrue(args.show_direct_reference);self.assertEqual(len(args.camera_pose),6)


if __name__=='__main__':unittest.main()
