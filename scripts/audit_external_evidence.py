"""Read-only live/saved Scene audits for the external-world validation suite."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
from google.protobuf.text_format import Parse
from gz.math7 import Quaterniond
from gz.msgs10.scene_pb2 import Scene

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from scripts.audit_visual_comparison import audit as audit_routes
from scripts.prepare_external_worlds import static_models


def capture_live(root,seconds):
    deadline=time.monotonic()+seconds;captured=[]
    while time.monotonic()<deadline:
        for config_file in root.rglob('flight_config.json'):
            folder=config_file.parent/'gazebo';target=folder/'live_vehicle_scene.pbtxt'
            if target.exists():continue
            try:
                config=json.loads(config_file.read_text());pid=config['px4_pid']
                if Path(f'/proc/{pid}/exe').resolve()!=Path(config['px4_binary']).resolve():continue
                session=json.loads((folder/'session.json').read_text())
                if not session['partition'].startswith('pso_'):raise ValueError('Not an owned partition')
                payload=dict(service=f'/world/{config["world"]}/scene/info',module='gz.msgs10.empty_pb2',
                             **{'class':'Empty'},request='',reply='Scene',timeout=4000)
                reply=subprocess.run([sys.executable,'-m','pso_flight_demo.transport_worker'],
                    input=json.dumps(payload)+'\n',capture_output=True,text=True,
                    env=dict(os.environ,GZ_PARTITION=session['partition']),cwd=ROOT,timeout=8)
                data=json.loads(reply.stdout)
                if not data.get('ok'):continue
                scene=Parse(data['body'],Scene())
                vehicles=[m for m in scene.model if m.name in ('pso_x500','x500','x500_0')]
                if not vehicles:continue
                assert [m.name for m in vehicles]==['pso_x500'],'Duplicate execution vehicle'
                target.write_text(data['body'])
                p=vehicles[0].pose.position
                record=dict(config=str(config_file),scene=str(target),execution_models=[m.name for m in vehicles],
                            measured_scene_pose_enu=[p.x,p.y,p.z],partition=session['partition'])
                (folder/'vehicle_spawn_audit.json').write_text(json.dumps(record,indent=2)+'\n')
                captured.append(record);print('LIVE SCENE PASS',str(config_file),flush=True)
            except (OSError,KeyError,json.JSONDecodeError,subprocess.TimeoutExpired):continue
        suite=root/'px4_suite.json'
        if suite.exists() and len(json.loads(suite.read_text()))==6:break
        time.sleep(1)
    capture_index=root/'live_scene_captures.json'
    if capture_index.exists():capture_index=root/f'live_scene_captures_{time.time_ns()}.json'
    capture_index.write_text(json.dumps(captured,indent=2)+'\n')


def pose_check(xml,message):
    values=list(map(float,xml.findtext('pose','0 0 0 0 0 0').split()))
    p=message.position;q=message.orientation
    np.testing.assert_allclose([p.x,p.y,p.z],values[:3],atol=1e-6)
    rotation=Quaterniond(*values[3:]);expected=np.array([rotation.w(),rotation.x(),rotation.y(),rotation.z()])
    actual=np.array([q.w,q.x,q.y,q.z])
    assert np.allclose(actual,expected,atol=1e-6) or np.allclose(actual,-expected,atol=1e-6)


def geometry_check(source,scene_file):
    world=ET.parse(source).getroot().find('world');scene=Parse(scene_file.read_text(),Scene())
    models={m.name:m for m in scene.model};count=0
    for model in world.findall('model'):
        actual=models[model.get('name')];pose_check(model,actual.pose)
        links={l.name.split('::')[-1]:l for l in actual.link}
        for link in model.findall('link'):
            found=links[link.get('name')];pose_check(link,found.pose)
            # SceneBroadcaster supplies visual geometry, not physical collision
            # messages for these worlds. Audit actual rendered shapes here and
            # separately compare the complete runtime SDF collision subtrees.
            visuals={v.name.split('::')[-1]:v for v in found.visual}
            assert len(visuals)==len(link.findall('visual'))
            for visual in link.findall('visual'):
                c=visuals[visual.get('name')];pose_check(visual,c.pose)
                shape=visual.find('geometry')[0]
                if shape.tag=='box':
                    size=c.geometry.box.size;np.testing.assert_allclose([size.x,size.y,size.z],list(map(float,shape.findtext('size').split())))
                elif shape.tag=='cylinder':
                    np.testing.assert_allclose([c.geometry.cylinder.radius,c.geometry.cylinder.length],
                                               [float(shape.findtext('radius')),float(shape.findtext('length'))])
                elif shape.tag=='plane':
                    p=c.geometry.plane;np.testing.assert_allclose([p.normal.x,p.normal.y,p.normal.z],list(map(float,shape.findtext('normal').split())))
                    np.testing.assert_allclose([p.size.x,p.size.y],list(map(float,shape.findtext('size').split())))
                else:raise AssertionError('Unreviewed geometry '+shape.tag)
                count+=1
    assert any(light.name=='sun' for light in scene.light),'Missing world illumination'
    runtime=Path(json.loads((scene_file.parent/'session.json').read_text())['world'])
    assert static_models(ET.parse(runtime).getroot().find('world'))==static_models(world),'Runtime SDF changed static collision/visual geometry'
    return dict(source=str(source),runtime_world=str(runtime),scene=str(scene_file),
        static_models=len(world.findall('model')),rendered_visuals_verified=count,
        runtime_collision_subtrees_preserved=len(world.findall('.//collision')),
        limitation='Scene contains visuals; physical collision preservation checked against the exact runtime SDF')


def saved(root):
    results=[]
    for phase in ['replay','px4','regression-after']:
        suite=root/(phase+'_suite.json')
        if not suite.exists():continue
        for record in json.loads(suite.read_text()):
            if record['status']!='PASS':
                results.append(dict(test=record['test'],status='FAIL',log=record['log']));continue
            run=Path(record['output']);routes=audit_routes(run)
            source=json.loads((run/'world.json').read_text())['source']
            geometries=[geometry_check(source,f) for f in run.rglob('overlay_scene.pbtxt')]
            results.append(dict(test=record['test'],status='PASS',routes=routes,geometry=geometries))
    (root/'external_scene_audit.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps([dict(test=r['test'],status=r['status']) for r in results],indent=2))
    return 0 if results and all(r['status']=='PASS' for r in results) else 2


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output-root',required=True,type=Path)
    p.add_argument('--capture-live',type=float,help='Seconds to observe owned running PX4 sessions; no control calls')
    args=p.parse_args()
    if args.capture_live is not None:capture_live(args.output_root.resolve(),args.capture_live);return 0
    return saved(args.output_root.resolve())


if __name__=='__main__':raise SystemExit(main())
