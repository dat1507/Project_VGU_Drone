"""Read-only audit of saved Gazebo reference coordinates, trail and cleanup.

Run with the planner environment / Gazebo Python bindings. This audits transport
evidence; visible rendering still requires inspection of the saved GUI PNGs.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from google.protobuf.text_format import Parse
from gz.math7 import Quaterniond, Vector3d
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.marker_pb2 import Marker
from gz.msgs10.marker_v_pb2 import Marker_V
from PIL import Image, ImageStat


FLIGHT_MODES=('px4','ardupilot')


def read(path):return json.loads(path.read_text())


def sample_count(execution):
    """PX4 counts DDS odometry samples; ArduPilot counts measured MAVLink/ground-truth samples."""
    return execution.get('odometry_samples' if execution.get('mode')=='px4' else 'measured_samples',0)


def audit(run):
    summary=read(run/'summary.json')
    assert summary['success'],f'{run}: execution/planning failed'
    world=read(run/'world.json')
    assert hashlib.sha256((run/'source.sdf').read_bytes()).hexdigest()==world['sha256']
    assert hashlib.sha256(Path(world['source']).read_bytes()).hexdigest()==world['sha256'],'Source SDF changed'
    routes={a:read(run/f'{a}.json') for a in ('standard','enhanced') if (run/f'{a}.json').exists()}
    reports=[]
    for file in sorted(run.rglob('overlay.json')):
        overlay=read(file);folder=file.parent
        assert overlay.get('cleanup')=='removed',f'{file}: marker cleanup incomplete'
        scene=Parse((folder/'overlay_scene.pbtxt').read_text(),Scene())
        models={m.name:m for m in scene.model}
        count=0
        for algorithm,r in routes.items():
            chosen=r['selected_path'];expected=np.array(r['selected_waypoints'])
            name=f'pso_reference_{algorithm}_{chosen}'
            assert name in models,f'{folder}: {algorithm} reference absent'
            item=next(i for i in overlay['models'] if i['name']==name)
            np.testing.assert_allclose(item['points'],expected,atol=1e-9)
            assert item['collision_segments']==r[chosen]['collision_segments']
            model=models[name]
            assert not any(link.collision for link in model.link),'Physical overlay collision found'
            visuals={v.name.split('::')[-1]:v for link in model.link for v in link.visual}
            for i,(a,b) in enumerate(zip(expected,expected[1:])):
                if np.linalg.norm(b-a)<1e-9:continue
                v=visuals[f'segment_{i}'];p=v.pose.position;q=v.pose.orientation
                rotation=Quaterniond(q.w,q.x,q.y,q.z);half=v.geometry.box.size.x/2
                mid=np.array([p.x,p.y,p.z])
                delta=rotation.rotate_vector(Vector3d(half,0,0))
                direction=np.array([delta.x(),delta.y(),delta.z()])
                np.testing.assert_allclose(mid-direction,a,atol=1e-6)
                np.testing.assert_allclose(mid+direction,b,atol=1e-6)
                if i in item['collision_segments']:
                    color=v.material.emissive
                    np.testing.assert_allclose([color.r,color.g,color.b],[1,.03,.02],atol=1e-6)
                count+=1
            for i,p in enumerate(expected):
                if f'waypoint_{i}' in visuals:
                    pos=visuals[f'waypoint_{i}'].pose.position
                    np.testing.assert_allclose([pos.x,pos.y,pos.z],p,atol=1e-6)
        for key,expected in [('start',next(iter(routes.values()))['start']),('goal',next(iter(routes.values()))['goal'])]:
            v=models['pso_reference_'+key].link[0].visual[0].pose.position
            np.testing.assert_allclose([v.x,v.y,v.z],expected,atol=1e-6)
        trail=folder/'actual_marker_sent.pbtxt'
        if trail.exists():
            m=Parse(trail.read_text(),Marker())
            np.testing.assert_allclose([m.scale.x,m.scale.y,m.scale.z],[1,1,1])
            samples=[json.loads(line)['point'] for line in (folder/'actual_track.jsonl').read_text().splitlines()]
            np.testing.assert_allclose([m.point[-1].x,m.point[-1].y,m.point[-1].z],samples[-1],atol=1e-6)
            listing=Parse((folder/'actual_marker_list.pbtxt').read_text(),Marker_V())
            assert any(m.id==100000 and m.ns=='pso_comparison' for m in listing.marker)
        cleanup=read(folder/'cleanup.json')
        assert all(p['exit_code'] is not None for p in cleanup['owned_processes'])
        assert not cleanup['warnings'],cleanup['warnings']
        sensors=folder/'sensor_preflight.json'
        if sensors.exists():
            check=read(sensors);assert check['ready'] and not check['missing']
            assert all(v['count']>=2 and v['last_stamp']>v['first_stamp'] for v in check['streams'].values())
        screen=folder/'planned_comparison.png'
        assert screen.is_file(),'No planned GUI screenshot'
        with Image.open(screen) as bitmap:
            assert max(ImageStat.Stat(bitmap.convert('RGB')).stddev)>2,'Blank GUI screenshot'
        reports.append(dict(session=str(folder),verified_primary_segments=count,
                            simultaneous_algorithms=list(routes),native_trail_verified=trail.exists(),
                            planned_screenshot=str(screen),screenshot_nonblank=True,cleanup='PASS'))
    assert reports,'No overlay evidence found'
    for r in routes.values():
        e=r['execution']
        if e.get('mode') in FLIGHT_MODES:
            assert e['success'] and e['status']=='LANDED_AFTER_ROUTE' and e['takeoff_observed']
            assert len(e['waypoint_arrivals'])==len(r['selected_waypoints'])
            assert sample_count(e)>0 and e['goal_error_m']<.3
    return dict(run=str(run),status='PASS',sessions=reports)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs',nargs='+',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    report=[audit(run.resolve()) for run in args.runs]
    text=json.dumps(report,indent=2)+'\n'
    if args.output:args.output.write_text(text)
    print(text,end='')


if __name__=='__main__':main()
