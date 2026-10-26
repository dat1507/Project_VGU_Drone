"""Create offline environment-only copies; never write the external originals.

The source X500 includes identify execution vehicles, not static obstacles.
PX4's owned session spawns its installed, sensor-equipped X500 at the chosen A.
"""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def canonical(element):
    return [element.tag,dict(sorted(element.attrib.items())),(element.text or '').strip(),
            [canonical(child) for child in element]]


def static_models(world):
    return {m.get('name'):canonical(m) for m in world.findall('model') if m.findtext('static') in ('true','1')}


def prepare(source_dir,output_dir,sun,ground):
    output_dir=Path(output_dir);output_dir.mkdir(parents=True,exist_ok=True)
    source_dir=Path(source_dir)
    manifest=dict(resource_policy='Offline inline Sun/Ground Plane; application owns the only execution X500',worlds=[])
    for name in ('obstacle_world','sparse_world'):
        source=source_dir/(name+'.sdf');tree=ET.parse(source);world=tree.getroot().find('world')
        before=static_models(world);changes=[];vehicles=[]
        for include in list(world.findall('include')):
            uri=include.findtext('uri');model_name=include.findtext('name')
            if model_name in ('x500','x500_0'):
                reviewed={'obstacle_world':('x500_0','model://x500'),
                    'sparse_world':('x500','file:///home/vboxuser/.gz/fuel/fuel.gazebosim.org/rrobertson/models/x500/1')}
                if (model_name,uri)!=reviewed[name]:
                    raise ValueError('Unreviewed vehicle include; refusing to remove: '+str(uri))
                vehicles.append(dict(name=model_name,uri=uri,pose=include.findtext('pose'),
                    role=('source execution vehicle; original missing Fuel X500 internals cannot be verified' if uri.startswith('file:///home/vboxuser/')
                          else 'local PX4 model://x500 execution vehicle; installed sensors and motor model verified')))
                world.remove(include)
                changes.append('Remove execution-vehicle include only; planner/replay environment is airframe-free, owned PX4 spawns local model://x500')
            elif uri=='https://fuel.gazebosim.org/1.0/openrobotics/models/Sun':
                light=ET.parse(sun).getroot().find('light')
                if light is None:raise ValueError('Cached Sun must contain a native light')
                world.remove(include);world.append(copy.deepcopy(light))
                changes.append('Inline cached OpenRobotics Sun/3 directional light unchanged: '+str(sun))
            elif uri=='https://fuel.gazebosim.org/1.0/openrobotics/models/Ground Plane':
                floor=ET.parse(ground).getroot().find('model')
                if floor is None or floor.findtext('static')!='true':raise ValueError('Expected cached static ground plane')
                world.remove(include);world.append(copy.deepcopy(floor))
                changes.append('Inline cached OpenRobotics Ground Plane/5 unchanged, including 100x100 plane and friction: '+str(ground))
            else:raise ValueError('Unreviewed include; refusing to remove or replace: '+str(uri))
        if name=='obstacle_world':
            for system,library in [('Physics','physics'),('UserCommands','user-commands'),('SceneBroadcaster','scene-broadcaster')]:
                ET.SubElement(world,'plugin',name='gz::sim::systems::'+system,filename=f'gz-sim-{library}-system')
            changes.append('Add standard Physics/UserCommands/SceneBroadcaster for standalone Gazebo loading; no physics parameters changed')
        after=static_models(world)
        assert all(after.get(n)==v for n,v in before.items()),'Source obstacle/floor geometry changed'
        target=output_dir/(name+'_validated.sdf')
        # Refuse to overwrite a reviewed copy with different content.
        raw=ET.tostring(tree.getroot(),encoding='utf-8',xml_declaration=True)+b'\n'
        if target.exists() and target.read_bytes()!=raw:raise FileExistsError('Refusing to replace changed validated world: '+str(target))
        target.write_bytes(raw)
        manifest['worlds'].append(dict(source=str(source.resolve()),source_sha256=sha(source),
            validated_file=target.name,validated_sha256=sha(target),world_name=world.get('name'),
            sdf_version=tree.getroot().get('version'),preserved_static_models=list(before),
            static_model_sha256={n:hashlib.sha256(json.dumps(v,sort_keys=True).encode()).hexdigest() for n,v in before.items()},
            static_models_preserved=True,removed_execution_vehicles=vehicles,changes=changes))
    manifest['embedded_assets']={str(p):sha(p) for p in (sun,ground)}
    (output_dir/'repair_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    return manifest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source-dir',type=Path,default=ROOT.parent)
    parser.add_argument('--output-dir',type=Path,default=ROOT/'worlds/external_validated')
    cache=Path.home()/'.gz/fuel/fuel.gazebosim.org/openrobotics/models'
    parser.add_argument('--sun',type=Path,default=cache/'sun/3/model.sdf')
    parser.add_argument('--ground',type=Path,default=cache/'ground plane/5/model.sdf')
    args=parser.parse_args()
    print(json.dumps(prepare(args.source_dir,args.output_dir,args.sun,args.ground),indent=2))


if __name__=='__main__':main()
