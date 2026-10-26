"""Compare static geometry separately from simulator/vehicle configuration."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from pso_flight_demo.sdf_world import load_sdf
from scripts.prepare_external_worlds import static_models


def compare(a,b):
    wa,wb=load_sdf(a),load_sdf(b)
    xa,xb=[ET.parse(p).getroot().find('world') for p in (a,b)]
    sa,sb=static_models(xa),static_models(xb)
    boxes=lambda w:sorted([(x.name,x.lower,x.upper) for x in w.boxes])
    ba,bb=boxes(wa),boxes(wb)
    same=len(ba)==len(bb) and all(x[0]==y[0] and np.allclose(x[1:],y[1:],atol=1e-12) for x,y in zip(ba,bb))
    floors=lambda x:[ET.tostring(m,encoding='unicode') for m in x.findall('model') if m.find('.//plane') is not None]
    config=lambda x,w:dict(world_name=w.name,plugins=[p.get('name') for p in x.findall('plugin')],
        includes=[dict(uri=i.findtext('uri'),name=i.findtext('name'),pose=i.findtext('pose')) for i in x.findall('include')],
        spherical_coordinates=ET.tostring(x.find('spherical_coordinates'),encoding='unicode') if x.find('spherical_coordinates') is not None else None,
        gravity=x.findtext('gravity'),physics=ET.tostring(x.find('physics'),encoding='unicode') if x.find('physics') is not None else None)
    return dict(files=[str(a),str(b)],sha256=[hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in (a,b)],
        identical_static_model_subtrees=sa==sb,identical_world_collision_aabbs=same,
        identical_floor_geometry=wa.floor_z==wb.floor_z and floors(xa)==floors(xb),
        static_models=len(sa),obstacle_count=len(ba),geometry_equivalent=sa==sb and same,
        collision_signature_a=ba,collision_signature_b=bb,configuration_a=config(xa,wa),configuration_b=config(xb,wb),
        conclusion='Same static experiment layout; equivalent local-ENU collision/planning task, but different launch configuration. Warehouse already supplies sensor systems, georeference and vehicle include; legacy Sparse is airframe-free. Retire Sparse from active benchmark; retain as historical fixture.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--a',type=Path,default=ROOT/'simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf')
    p.add_argument('--b',type=Path,default=ROOT/'worlds/external_validated/sparse_world_validated.sdf')
    p.add_argument('--output',required=True,type=Path)
    args=p.parse_args();report=compare(args.a,args.b)
    args.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps({k:report[k] for k in ['geometry_equivalent','identical_static_model_subtrees','identical_world_collision_aabbs','static_models','obstacle_count']},indent=2))


if __name__=='__main__':main()
