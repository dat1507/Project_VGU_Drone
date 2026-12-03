"""Audit saved routes, 8 rendered obstacles, visual-only reference and real flight.

This checks coordinates/geometry and nonblank images; inspect PNGs separately
for human-readable framing. No control calls or simulation writes are made.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np
from google.protobuf.text_format import Parse
from gz.msgs10.scene_pb2 import Scene

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.audit_visual_comparison import audit
from scripts.audit_external_evidence import geometry_check
from scripts.select_random8_demo import minimum_aabb_clearance
from pso_flight_demo.sdf_world import load_sdf
from pso_flight_demo.geometry import FlightEnvironment


FLIGHT_DIRECTORIES={'px4':'pso_x500','ardupilot':'pso_iris'}  # evidence folder -> spawned execution model


def verify(run):
    report = audit(run)
    assert all(s['native_trail_verified'] for s in report['sessions']), 'Missing measured GUI trail'
    world = load_sdf(ROOT / 'worlds/research/random_8_obstacles.sdf')
    assert len(world.boxes) == 8
    report['geometry'] = []
    for file in run.rglob('overlay.json'):
        data = json.loads(file.read_text())
        direct = data['direct_reference']
        assert direct['collision'] and direct['visual_only'] and not direct['sent_to_executor']
        assert world.environment(*direct['points'], .6, .25).collision_mask(direct['points'])[0]
        scene = Parse((file.parent / 'overlay_scene.pbtxt').read_text(), Scene())
        reference = next(m for m in scene.model if m.name == 'pso_reference_direct')
        assert not any(link.collision for link in reference.link)
        assert len([m for m in scene.model if m.name.startswith('random8_')]) == 8
        assert any(v['name'] == 'pso_reference_direct' and v['coordinates_verified']
                   and v['collisions'] == 0 for v in data['scene_verification'])
        labels = {item['text'] for item in data['labels']}
        assert {'A START', 'B GOAL'} <= labels
        for algorithm in ('standard', 'enhanced'):
            route = run / (algorithm + '.json')
            if route.exists():
                points = json.loads(route.read_text())['selected_waypoints']
                assert {algorithm[0].upper() + str(i) for i in range(len(points))} <= labels
        report['geometry'].append(geometry_check(world.source, file.parent / 'overlay_scene.pbtxt'))
    report['measured_flights'] = []
    for file in run.rglob('telemetry.csv'):
        if file.parent.name not in FLIGHT_DIRECTORIES:
            continue
        model = FLIGHT_DIRECTORIES[file.parent.name]
        rows = list(csv.DictReader(file.open()))
        points = np.array([[float(row[k]) for k in ('x_enu_m', 'y_enu_m', 'z_enu_m')] for row in rows])
        clearance = minimum_aabb_clearance(points, world.boxes)
        assert clearance >= .85, f'Measured trajectory violates .85 m obstacle buffer: {clearance}'
        config = json.loads((file.parent / 'flight_config.json').read_text())
        measured_env = FlightEnvironment(world.boxes,
            [*config['bounds'][0][:2],config['floor_z']-.5],config['bounds'][1],.6,.25)
        assert not measured_env.collision_mask(points)[0], (
            'Measured trajectory intersects a safety-inflated AABB or leaves bounds; '
            'Euclidean clearance alone does not certify conservative AABB corners')
        assert rows[-1]['landed'] == 'True' and rows[-1]['armed'] == 'False'
        spawn_file = file.parent / 'gazebo/vehicle_spawn_audit.json'
        if spawn_file.exists():
            spawn = json.loads(spawn_file.read_text())
            assert spawn['execution_models'] == [model]
            live_scene_snapshot = True
        elif model == 'pso_iris':
            import xml.etree.ElementTree as ET
            runtime = ET.parse(file.parent / 'sitl_world.sdf').getroot().find('world')
            assert not any('iris' in (m.get('name') or '').lower() for m in runtime.findall('model'))
            assert not any('iris' in (i.findtext('name') or i.findtext('uri') or '').lower()
                           for i in runtime.findall('include'))
            adapter = (ROOT / 'pso_flight_demo/ardupilot_adapter.py').read_text()
            assert adapter.count("sim.request('create', EntityFactory(sdf=include, name=MODEL") == 1
            assert "MODEL = 'pso_iris'" in adapter and config['model'] == 'pso_iris'
            spawn = dict(execution_models=['pso_iris'],live_scene_snapshot=False,
                evidence='Runtime world contains no Iris; ArduPilot adapter has one pso_iris spawn request')
            live_scene_snapshot = False
        else:
            # No concurrent Scene observer was attached to this run. Verify
            # the deterministic spawn path and runtime world; report the
            # missing live snapshot instead of presenting it as readback.
            import xml.etree.ElementTree as ET
            runtime = ET.parse(file.parent / 'sitl_world.sdf').getroot().find('world')
            assert not any('x500' in (m.get('name') or '').lower() for m in runtime.findall('model'))
            assert not any('x500' in (i.findtext('name') or i.findtext('uri') or '').lower()
                           for i in runtime.findall('include'))
            adapter = (ROOT / 'pso_flight_demo/px4_adapter.py').read_text()
            spawn_call = "sim.request('create',EntityFactory(sdf=include,name='pso_x500'"
            assert adapter.count(spawn_call) == 1
            assert config['model'] == 'pso_x500'
            px4_log = (file.parent / 'gazebo/px4.log').read_text()
            assert f'world: {config["world"]}, model: pso_x500' in px4_log
            spawn = dict(execution_models=['pso_x500'],live_scene_snapshot=False,
                evidence='Runtime world contains no X500; adapter has one spawn request; PX4 bridge logs pso_x500')
            live_scene_snapshot = False
        report['measured_flights'].append(dict(telemetry=str(file), samples=len(points),
            min_continuous_physical_aabb_clearance_m=clearance,
            measured_inflated_aabb_collision=False,radius_m=.6,margin_m=.25,
            landed=True, disarmed=True, single_x500=model == 'pso_x500', execution_model=model,
            live_scene_snapshot=live_scene_snapshot,spawn_verification=spawn.get('evidence','Scene readback')))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = [verify(run.resolve()) for run in args.runs]
    args.output.write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps([dict(run=r['run'], status=r['status'], flights=r['measured_flights']) for r in result], indent=2))


if __name__ == '__main__':
    main()
