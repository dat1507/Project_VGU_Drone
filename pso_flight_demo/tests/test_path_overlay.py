"""Independent geometry reconstruction and fail-closed scenario checks."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from pso_flight_demo.e2e import main,validate_px4_scenario
from pso_flight_demo.gazebo_runner import marker_sdf
from pso_flight_demo.geometry import AABB,FlightEnvironment
from pso_flight_demo.path_overlay import PathOverlay,segments_in_collision
from pso_flight_demo.sdf_world import load_sdf,inspect_world

ROOT=Path(__file__).resolve().parents[2]


class OverlayTests(unittest.TestCase):
    def test_measured_marker_coordinates_are_not_scaled_or_flattened(self):
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as directory:
            messages=[]
            overlay=PathOverlay.__new__(PathOverlay)
            overlay.args=SimpleNamespace(show_actual_track=True)
            overlay.sim=SimpleNamespace(output=Path(directory),request=lambda service,msg:messages.append(msg))
            overlay.native=True;overlay.current='standard';overlay.points=[];overlay.last_update=0
            points=[[-6,-4,3.2],[-5,-3,4.5]]
            for p in points:
                overlay.last_update=0;overlay.track(p,'test_measured_odometry')
            marker=messages[-1].marker[0]
            self.assertEqual([marker.scale.x,marker.scale.y,marker.scale.z],[1,1,1])
            np.testing.assert_allclose([[p.x,p.y,p.z] for p in marker.point[:2]],points)
            self.assertEqual(len((Path(directory)/'actual_track.jsonl').read_text().splitlines()),2)

    def test_dashes_keep_every_collision_segment_visible(self):
        root=ET.fromstring(marker_sdf('test',[[0,0,2],[2,0,3],[4,0,4]],'0 1 1 1',collisions=[1],dashed=True))
        self.assertGreater(len(root.findall('.//visual')),2)
        red=root.find('.//visual[@name="segment_1_dash_0"]')
        self.assertEqual(red.findtext('material/emissive'),'1 0.03 0.02 1')
        self.assertAlmostEqual(float(red.findtext('geometry/box/size').split()[0]),np.sqrt(5))

    def test_dash_phase_survives_short_spline_segments(self):
        path=np.c_[np.linspace(0,2,201),np.zeros(201),np.ones(201)*2]
        root=ET.fromstring(marker_sdf('test',path,'0 1 1 1',dashed=True))
        drawn=sum(float(e.text.split()[0]) for e in root.findall('.//box/size'))
        self.assertGreater(drawn,.9);self.assertLess(drawn,1.4)

    def test_rotated_visual_endpoints_reconstruct_exact_3d_path(self):
        from gz.math7 import Pose3d,Vector3d
        points=np.array([[-6,-4,3.2],[-2,1,5.5],[0,1,2],[6,4,3.2]])
        root=ET.fromstring(marker_sdf('test',points,'0 1 1 1',collisions=[1],waypoints=True))
        self.assertFalse(root.findall('.//collision'))
        for i,(a,b) in enumerate(zip(points,points[1:])):
            visual=root.find(f'.//visual[@name="segment_{i}"]')
            values=list(map(float,visual.findtext('pose').split()))
            pose=Pose3d(*values);distance=float(visual.findtext('geometry/box/size').split()[0])
            for sign,expected in [(-1,a),(1,b)]:
                actual=pose.pos()+pose.rot().rotate_vector(Vector3d(sign*distance/2,0,0))
                np.testing.assert_allclose([actual.x(),actual.y(),actual.z()],expected,atol=1e-10)
        self.assertEqual(root.find('.//visual[@name="segment_1"]/material/emissive').text,'1 0.03 0.02 1')
        self.assertEqual(len(root.findall('.//sphere')),4)

    def test_continuous_segment_collision_indices_use_clearance(self):
        env=FlightEnvironment([AABB('block',(-.2,-.2,1),(.2,.2,3))],[-5,-5,0],[5,5,6],.6,.25)
        points=[[-2,0,2],[2,0,2],[2,2,4]]
        self.assertEqual(segments_in_collision(points,env),[0])

    def test_missing_collision_and_visual_assets_and_include_are_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'world.sdf'
            for element in [
                '<include><uri>model://missing_pso_model</uri></include>',
                '<model name="m"><static>true</static><link name="l"><collision name="c"><geometry><mesh><uri>missing.stl</uri></mesh></geometry></collision></link></model>',
                '<model name="m"><static>true</static><link name="l"><visual name="v"><geometry><mesh><uri>missing.dae</uri></mesh></geometry></visual></link></model>']:
                path.write_text('<sdf version="1.9"><world name="invalid">'+element+'</world></sdf>')
                report=inspect_world(path)
                self.assertFalse(report['usable_for_replay']);self.assertTrue(report['resource_resolution_errors'])

    def test_no_bounds_invented_in_inspection(self):
        report=inspect_world(ROOT/'worlds/empty.sdf')
        self.assertTrue(report['usable_for_replay']);self.assertIsNone(report['physical_world_bounds'])
        self.assertEqual(report['floor_z'],0);self.assertEqual(report['static_obstacle_count'],0)

    def test_invalid_coordinates_fail_before_session_creation(self):
        from unittest.mock import patch
        for start,goal in [(['nan','0','2'],['3','2','3']),(['0','0','2'],['0','0','2']),(['0','0','.2'],['3','2','3'])]:
            with tempfile.TemporaryDirectory() as d,patch('pso_flight_demo.gazebo_runner.GazeboSession') as session,redirect_stdout(io.StringIO()):
                code=main(['demo','--world',str(ROOT/'worlds/empty.sdf'),'--start',*start,'--goal',*goal,
                           '--mode','px4','--output',str(Path(d)/'invalid')])
                self.assertEqual(code,2);session.assert_not_called()
                self.assertTrue((Path(d)/'invalid/failure.json').exists())

    def test_px4_spawn_and_landing_columns_and_no_tolerant_px4(self):
        from types import SimpleNamespace
        env=FlightEnvironment([AABB('shelf',(-1,-1,.5),(1,1,1))],[-5,-5,1.5],[5,5,6],.2,.1)
        args=SimpleNamespace(radius=.2,margin=.1,allow_collisions=False)
        world=SimpleNamespace(floor_z=0,boxes=env.boxes)
        with self.assertRaisesRegex(ValueError,'spawn/takeoff'):
            validate_px4_scenario(world,env,[0,0,3],[3,2,3],args)
        with self.assertRaisesRegex(ValueError,'goal/landing'):
            validate_px4_scenario(world,env,[3,2,3],[0,0,3],args)
        args.allow_collisions=True
        with self.assertRaisesRegex(ValueError,'replay'):
            validate_px4_scenario(world,env,[3,2,3],[4,2,3],args)


if __name__=='__main__':unittest.main()
