"""Seeded native obstacles: active avoidance8 demo, or historical dense layout.

No PSO output is used to place/carve obstacles. Reusing an output with different
bytes is refused; choose a new file for a different seed/configuration.
"""
import argparse
import copy
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np


def generate(seed=20261026,obstacles=8,dimensions=(20.,16.,8.),height_range=(3.6,6.5),min_separation=.8,layout='avoidance8'):
    w,d,h=map(float,dimensions);lo,hi=map(float,height_range)
    if not np.isfinite([w,d,h,lo,hi,min_separation]).all() or min(w,d)<12 or h<4 or lo<=0 or hi<lo or hi>h-.2 or min_separation<0:
        raise ValueError('Invalid dimensions/height range/separation')
    if not isinstance(obstacles,int) or obstacles<1:raise ValueError('Positive obstacle count required')
    if layout not in ('avoidance8','dense'):raise ValueError('Unknown layout')
    if layout=='avoidance8' and obstacles!=8:raise ValueError('avoidance8 requires exactly eight primary obstacles')
    rng=np.random.default_rng(seed)
    root=ET.Element('sdf',version='1.9');world=ET.SubElement(root,'world',name='random8_obstacles' if layout=='avoidance8' else 'dense_random_world')
    for system,lib in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster')]:
        ET.SubElement(world,'plugin',name='gz::sim::systems::'+system,filename='gz-sim-'+lib+'-system')
    ET.SubElement(world,'gravity').text='0 0 -9.8'
    light=ET.SubElement(world,'light',name='sun',type='directional')
    for tag,text in [('pose','0 0 15 0 0 0'),('diffuse','.9 .9 .9 1'),('direction','-.3 .2 -1'),('cast_shadows','true')]:ET.SubElement(light,tag).text=text
    floor=ET.SubElement(world,'model',name='ground_plane');ET.SubElement(floor,'static').text='true'
    link=ET.SubElement(floor,'link',name='ground')
    for tag in ['collision','visual']:
        element=ET.SubElement(link,tag,name='ground_'+tag);plane=ET.SubElement(ET.SubElement(element,'geometry'),'plane')
        ET.SubElement(plane,'normal').text='0 0 1';ET.SubElement(plane,'size').text=f'{w:g} {d:g}'
        if tag=='visual':
            material=ET.SubElement(element,'material')
            for field in ['ambient','diffuse']:ET.SubElement(material,field).text='.65 .65 .65 1'
    # This clear centre corridor is a declared calibration area, not evidence
    # that the hard clutter-crossing planning problem has been solved.
    baseline_y=-.375*d
    reserve_low=np.array([-.4*w,baseline_y-.8,0]);reserve_high=np.array([.4*w,baseline_y+.8,h])
    centres=rng.uniform([-.32*w,-.18*d],[.32*w,.32*d],size=(4,2)) if layout=='dense' else np.empty((0,2))
    kinds=rng.permutation(['box']*4+['cylinder']*4) if layout=='avoidance8' else None
    boxes=[];records=[];attempts=0
    while len(records)<obstacles and attempts<100000:
        attempts+=1
        kind=str(kinds[len(records)]) if layout=='avoidance8' else str(rng.choice(['box','cylinder','wall','overhang'],p=[.48,.28,.16,.08]))
        height=float(rng.uniform(lo,hi));bottom=0.
        if kind=='cylinder':
            radius=float(rng.uniform(.55,.85) if layout=='avoidance8' else rng.uniform(.32,.72));sx=sy=2*radius;yaw=0.
        elif kind=='wall':
            sx=float(rng.uniform(2.,3.8));sy=float(rng.uniform(.3,.55));yaw=float(rng.uniform(-math.pi,math.pi))
        else:
            sx=float(rng.uniform(.9,2.) if layout=='avoidance8' else rng.uniform(.65,1.75))
            sy=float(rng.uniform(.9,2.) if layout=='avoidance8' else rng.uniform(.65,1.75));yaw=float(rng.uniform(-math.pi,math.pi))
            if kind=='overhang':
                sx=float(rng.uniform(2.,3.8));sy=float(rng.uniform(.8,1.5))
                height=float(rng.uniform(lo,min(lo+1.,hi)))
                top_bottom=max(0.,h-height-.2);bottom=float(rng.uniform(min(2.8,top_bottom*.6),top_bottom))
        half=np.array([(abs(math.cos(yaw))*sx+abs(math.sin(yaw))*sy)/2,
                       (abs(math.sin(yaw))*sx+abs(math.cos(yaw))*sy)/2,height/2])
        if layout=='avoidance8':xy=rng.uniform([-.35*w,-.32*d],[.35*w,.32*d])
        elif rng.random()<.55:
            xy=centres[int(rng.integers(0,len(centres)))]+rng.normal(0,[2.5,2.1])
        else:xy=rng.uniform([-w/2+.4,-d/2+.4],[w/2-.4,d/2-.4])
        position=np.array([*xy,bottom+height/2]);low=position-half;high=position+half
        if np.any(low[:2]<[-w/2+.2,-d/2+.2]) or np.any(high[:2]>[w/2-.2,d/2-.2]):continue
        if layout=='dense' and np.all(high+.85>=reserve_low) and np.all(low-.85<=reserve_high):continue
        if any(np.all(high+min_separation>=a) and np.all(low-min_separation<=b) for a,b in boxes):continue
        index=len(records);name=f'{"random8" if layout=="avoidance8" else "dense"}_{kind}_{index:03d}'
        model=ET.SubElement(world,'model',name=name);ET.SubElement(model,'static').text='true'
        ET.SubElement(model,'pose').text=' '.join(f'{v:.12g}' for v in [*position,0,0,yaw])
        link=ET.SubElement(model,'link',name='body');geometry=ET.Element('geometry')
        if kind=='cylinder':
            shape=ET.SubElement(geometry,'cylinder');ET.SubElement(shape,'radius').text=f'{radius:.12g}';ET.SubElement(shape,'length').text=f'{height:.12g}'
        else:ET.SubElement(ET.SubElement(geometry,'box'),'size').text=' '.join(f'{v:.12g}' for v in [sx,sy,height])
        for tag in ['collision','visual']:
            element=ET.SubElement(link,tag,name=tag);element.append(copy.deepcopy(geometry))
            if tag=='visual':
                color={'box':'.4 .45 .5 1','cylinder':'.5 .45 .3 1','wall':'.45 .45 .45 1','overhang':'.5 .3 .3 1'}[kind]
                material=ET.SubElement(element,'material')
                for field in ['ambient','diffuse']:ET.SubElement(material,field).text=color
        boxes.append((low,high));records.append(dict(name=name,type=kind,position=position.tolist(),yaw=yaw,dimensions=[sx,sy,height],bottom=bottom))
    if len(records)!=obstacles:raise ValueError(f'Only placed {len(records)}/{obstacles}; no separation relaxation performed')
    ET.indent(root,space='  ')
    raw=ET.tostring(root,encoding='utf-8',xml_declaration=True)+b'\n'
    metadata=dict(generator_version=1,seed=seed,obstacles=obstacles,dimensions=[w,d,h],height_range=[lo,hi],
        min_separation=min_separation,coordinate_frame='GAZEBO_WORLD_ENU',units='m',
        world_sha256=hashlib.sha256(raw).hexdigest(),placement_attempts=attempts,cluster_centres=centres.tolist(),
        protected_centre_corridor=dict(lower=reserve_low.tolist(),upper=reserve_high.tolist(),inflation=.85),
        baseline=dict(start=[-w/3,baseline_y,2.5],goal=[w/3,baseline_y,2.5]),objects=records)
    if layout=='avoidance8':
        metadata.update(generator_version=2,layout='avoidance8',scenario_policy='No reserved corridor; A/B must be searched and certified against actual geometry')
        for key in ['protected_centre_corridor','baseline','cluster_centres']:metadata.pop(key)
    return raw,metadata


def save(output,raw,metadata):
    output=Path(output);output.parent.mkdir(parents=True,exist_ok=True)
    sidecar=output.with_suffix('.json');data=(json.dumps(metadata,indent=2)+'\n').encode()
    for file,content in [(output,raw),(sidecar,data)]:
        if file.exists() and file.read_bytes()!=content:raise FileExistsError(f'Refusing to overwrite different benchmark artifact: {file}')
    for file,content in [(output,raw),(sidecar,data)]:
        if not file.exists():file.write_bytes(content)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--layout',choices=['avoidance8','dense'],default='avoidance8')
    p.add_argument('--seed',type=int,default=20261026);p.add_argument('--obstacles',type=int,default=8)
    p.add_argument('--dimensions',nargs=3,type=float,default=[20,16,8]);p.add_argument('--height-range',nargs=2,type=float,default=[3.6,6.5])
    p.add_argument('--min-separation',type=float,default=.8);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();raw,metadata=generate(a.seed,a.obstacles,a.dimensions,a.height_range,a.min_separation,a.layout)
    save(a.output,raw,metadata);print(json.dumps({k:metadata[k] for k in ['seed','obstacles','world_sha256','placement_attempts']},indent=2))


if __name__=='__main__':main()
