"""Portable geometry/resource regressions for the reviewed external copies."""
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from pso_flight_demo.sdf_world import load_sdf,inspect_world
from pso_flight_demo.px4_adapter import simulation_world
from scripts.prepare_external_worlds import static_models,prepare

ROOT=Path(__file__).resolve().parents[2]
DATA=ROOT/'worlds/external_validated'


class ExternalWorldTests(unittest.TestCase):
    def test_unreviewed_x500_named_resource_is_not_silently_removed(self):
        with tempfile.TemporaryDirectory() as temp:
            source=Path(temp)/'sources';source.mkdir()
            (source/'obstacle_world.sdf').write_text('<sdf version="1.9"><world name="test"><include><uri>model://obstacle</uri><name>x500_0</name></include></world></sdf>')
            with self.assertRaisesRegex(ValueError,'Unreviewed vehicle'):
                prepare(source,Path(temp)/'output',Path('unused'),Path('unused'))

    def test_static_source_models_match_reviewed_manifest(self):
        manifest=json.loads((DATA/'repair_manifest.json').read_text())
        for entry in manifest['worlds']:
            target=DATA/entry['validated_file']
            self.assertEqual(hashlib.sha256(target.read_bytes()).hexdigest(),entry['validated_sha256'])
            world=ET.parse(target).getroot().find('world');models=static_models(world)
            for name,digest in entry['static_model_sha256'].items():
                self.assertEqual(hashlib.sha256(json.dumps(models[name],sort_keys=True).encode()).hexdigest(),digest)
            self.assertFalse(world.findall('include'))
            self.assertTrue(all(m.findtext('static') in ('true','1') for m in world.findall('model')))

    def test_both_copies_are_offline_supported_and_have_floor(self):
        for name in ['obstacle_world_validated.sdf','sparse_world_validated.sdf']:
            result=inspect_world(DATA/name)
            self.assertTrue(result['usable_for_replay'],result)
            self.assertEqual(result['resource_resolution_errors'],[])
            self.assertEqual(result['validation_errors'],[])
            self.assertEqual(result['floor_z'],0)
            self.assertEqual(result['excluded_execution_vehicles'],[])

    def test_cylinders_remain_conservative_aabbs_with_original_dimensions(self):
        world=load_sdf(DATA/'obstacle_world_validated.sdf')
        self.assertEqual(len(world.boxes),2)
        for box,center in zip(world.boxes,[[3,2,2.5],[6,5,2.5]]):
            np.testing.assert_allclose(box.lower,np.array(center)-[.4,.4,2.5])
            np.testing.assert_allclose(box.upper,np.array(center)+[.4,.4,2.5])
        self.assertTrue(any('cylinder conservatively' in d for d in world.diagnostics))

    def test_two_scenarios_per_world_clear_endpoints_and_keep_avoidance_meaningful(self):
        cases=json.loads((DATA/'scenarios.json').read_text())
        for name in ['obstacle_easy','obstacle_avoidance','sparse_easy','sparse_avoidance']:
            c=cases[name];world=load_sdf(DATA/c['world'])
            env=world.environment(c['start'],c['goal'],bounds=c.get('bounds'))
            for point in [c['start'],c['goal']]:self.assertFalse(env.collision_mask([point,point])[0],name)
            self.assertEqual(bool(env.collision_mask([c['start'],c['goal']])[0]),name.endswith('avoidance'))
            self.assertEqual(env.radius,.6);self.assertEqual(env.margin,.25)

    def test_px4_runtime_copy_does_not_duplicate_airframe_or_change_static_geometry(self):
        with tempfile.TemporaryDirectory() as temp:
            for name in ['obstacle_world_validated.sdf','sparse_world_validated.sdf']:
                source=DATA/name;out=Path(temp)/name;out.mkdir()
                world=load_sdf(source)
                derived=simulation_world(source,out,world.vehicle_names)
                wx=ET.parse(derived).getroot().find('world')
                self.assertEqual(static_models(wx),static_models(ET.parse(source).getroot().find('world')))
                self.assertFalse(wx.findall('include'))
                for system in ['Imu','AirPressure','Magnetometer','NavSat']:
                    self.assertTrue(any(p.get('name').endswith('::'+system) for p in wx.findall('plugin')))
                self.assertEqual(wx.findtext('spherical_coordinates/world_frame_orientation'),'ENU')


if __name__=='__main__':unittest.main()
