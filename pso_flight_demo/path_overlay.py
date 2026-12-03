"""Runtime-only reference visuals; no collision, inertia, or planner changes.

Reference geometry extends gazebo_runner.marker_sdf. Textured visual planes work
with Ogre2 (its native TEXT marker is unsupported). Native measured LINE_STRIP
uses the discovered /marker_array service (Marker_V -> Boolean). The server Scene
is read back before flight to prove visual placement.
"""
import json
import time
import xml.etree.ElementTree as ET

import numpy as np

from .gazebo_runner import marker_sdf

COLORS = {'standard': '0.02 0.85 1 1', 'enhanced': '1 0.08 0.8 1', 'enhanced_clearance': '1 0.55 0.0 1',
          'start': '0.1 1 0.1 1', 'goal': '1 0.9 0.02 1', 'actual': '1 1 1 1'}


def segments_in_collision(path, environment):
    pairs = np.array(list(zip(path[:-1], path[1:])), float)
    return np.flatnonzero(environment.collision_mask(pairs)).tolist() if len(pairs) else []


def view_points(routes, variants=False):
    return [p for r in routes for p in (r['raw_waypoints'] + r['smoothed_waypoints'] if variants
            else r.get('selected_waypoints', r['raw_waypoints']))]


class PathOverlay:
    def __init__(self, sim, routes, environment, args, current=None):
        self.sim, self.args, self.routes = sim, args, routes
        self.models, self.labels, self.points = [], [], []
        self.last_update = 0.
        self.current = current
        self.native = False
        self.manifest = dict(coordinate_frame='GAZEBO_WORLD_ENU', units='m', colors=COLORS,
                             actual_style='white measured LINE_STRIP',current=current, models=[], labels=[])
        show=args.show_paths
        reference=np.array(view_points(routes,args.show_variants))
        center=(reference.min(0)+reference.max(0))/2
        panel=np.array([center[0],center[1],reference[:,2].max()+2.5])
        self.label_angles=[np.pi/2,0,0]
        label_up=np.array([0.,0.,1.])
        camera=getattr(args,'camera_pose',None)
        if camera is not None:
            # Face texture labels towards the explicitly configured initial view.
            pitch,yaw=camera[4],camera[5]-np.pi/2
            self.label_angles=[np.pi/2-pitch,0,yaw]
            label_up=np.array([-np.sin(yaw)*np.sin(pitch),np.cos(yaw)*np.sin(pitch),np.cos(pitch)])
            panel=np.array([(environment.lower[0]+environment.upper[0])/2,reference[:,1].min()-5.5,reference[:,2].min()+.6])
        visible = [r for r in routes if show == 'both' or
                   show == r['algorithm'] or (show == 'selected' and (current is None or current == r['algorithm']))]
        for r in visible:
            algorithm=r['algorithm'];primary=r['selected_path'] or args.path
            if primary == 'auto':primary='raw'
            names = ['raw','smoothed'] if args.show_variants else [primary]
            for kind in names:
                path=r[kind+'_waypoints'];selected=kind == primary
                name=f'pso_reference_{algorithm}_{kind}'
                hits=segments_in_collision(path,environment)
                # Secondary curves are dotted; the execution polyline is solid.
                xml=marker_sdf(name,path,COLORS[algorithm],hits,
                               args.show_waypoints and selected,.075 if selected else .025,not selected)
                self.add_model(name,xml,dict(algorithm=algorithm,path_type=kind,primary=selected,
                    execution_selected=bool(r['selected_path']) and selected,points=path,collision_segments=hits))
                if args.show_path_labels:
                    p=panel-.5*len([i for i in self.labels if i.get('route_label')])*label_up
                    self.label(f'{algorithm.upper()} {kind} {r[kind]["length_m"]:.2f} m'
                               + (' UNSAFE' if hits else '')+(' [selected]' if selected and r['selected_path'] else
                                 ' [preview only]' if selected else ' [dashed]'),p,COLORS[algorithm],.42)
                    self.labels[-1]['route_label']=True
                if args.waypoint_indices and selected:
                    for i,p in enumerate(path):
                        self.label(f'{algorithm[0].upper()}{i}',np.array(p)+[0,0,.25],COLORS[algorithm],.2)
        if visible:
            if getattr(args,'show_direct_reference',False):
                direct=[routes[0]['start'],routes[0]['goal']]
                blocked=bool(environment.collision_mask(direct)[0])
                self.add_model('pso_reference_direct',marker_sdf('pso_reference_direct',direct,'1 .6 .04 1',width=.045,dashed=True),
                    dict(kind='direct_reference',points=direct,visual_only=True,execution_selected=False,collision=blocked))
                self.manifest['direct_reference']=dict(points=direct,collision=blocked,visual_only=True,sent_to_executor=False)
                if args.show_path_labels:self.label('AMBER dashed: DIRECT A-B '+('BLOCKED' if blocked else 'clear')+' [visual only]',panel+1.3*label_up,'1 .6 .04 1',.38)
            for label,key,p in [('A START','start',routes[0]['start']),('B GOAL','goal',routes[0]['goal'])]:
                name='pso_reference_'+key
                xml=marker_sdf(name,[p],COLORS[key],waypoints=True)
                root=ET.fromstring(xml);root.find('.//radius').text='.23'
                self.add_model(name,ET.tostring(root,encoding='unicode'),dict(kind=key,points=[p]))
                if args.show_path_labels:self.label(label,np.array(p)+[0,0,.6],COLORS[key],.42)
            if args.show_path_labels:
                self.label('CYAN Standard | MAGENTA Enhanced | WHITE measured | RED collision',panel+.7*label_up,'1 1 1 1',.38)
        if self.labels:self.create_labels()
        if sim.gui and args.show_actual_track:
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                info=sim.node.service_info('/marker_array')
                if info:break
                time.sleep(.1)
            else:raise RuntimeError('GUI MarkerManager /marker_array unavailable; cannot display labels/track')
            self.native=True
            self.manifest['marker_service']=[dict(request=i.req_type_name,response=i.rep_type_name) for i in info]
        self.verify_scene()
        self.save()
        sim.overlay=self

    def add_model(self,name,xml,metadata):
        from gz.msgs10.entity_factory_pb2 import EntityFactory
        self.sim.request('create',EntityFactory(name=name,sdf=xml,allow_renaming=False))
        (self.sim.output/(name+'.sdf')).write_text(xml)
        self.models.append(name)
        self.manifest['models'].append(dict(name=name,**metadata))

    def label(self,text,point,color,size):
        self.labels.append(dict(text=text,point=list(map(float,point)),color=color,size=size))

    def marker(self,identifier,kind,color):
        from gz.msgs10.marker_pb2 import Marker
        m=Marker(ns='pso_comparison',id=identifier,type=kind,action=Marker.ADD_MODIFY)
        m.pose.orientation.w=1
        for field in ('ambient','diffuse','emissive'):
            c=getattr(m.material,field);c.r,c.g,c.b,c.a=map(float,color.split())
        return m

    def create_labels(self):
        from PIL import Image,ImageDraw,ImageFont
        font=ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',32)
        root=ET.Element('sdf',version='1.9');model=ET.SubElement(root,'model',name='pso_reference_labels')
        ET.SubElement(model,'static').text='true';link=ET.SubElement(model,'link',name='labels')
        for i,item in enumerate(self.labels,1):
            bbox=font.getbbox(item['text']);w=bbox[2]+16;h=48
            bitmap=Image.new('RGB',(w,h),(18,22,30))
            rgb=tuple(int(float(c)*255) for c in item['color'].split()[:3])
            ImageDraw.Draw(bitmap).text((8,4-bbox[1]),item['text'],font=font,fill=rgb)
            asset=self.sim.output/f'label_{i}.png';bitmap.save(asset)
            visual=ET.SubElement(link,'visual',name=f'label_{i}')
            ET.SubElement(visual,'pose').text=' '.join(map(str,[*item['point'],*self.label_angles]))
            ET.SubElement(visual,'cast_shadows').text='false'
            geometry=ET.SubElement(visual,'geometry');plane=ET.SubElement(geometry,'plane')
            ET.SubElement(plane,'normal').text='0 0 1'
            ET.SubElement(plane,'size').text=f'{item["size"]*w/h} {item["size"]}'
            material=ET.SubElement(visual,'material')
            ET.SubElement(material,'ambient').text='1 1 1 1'
            ET.SubElement(material,'diffuse').text='1 1 1 1'
            ET.SubElement(material,'emissive').text='0 0 0 1'
            metal=ET.SubElement(ET.SubElement(material,'pbr'),'metal')
            ET.SubElement(metal,'albedo_map').text=str(asset)
            ET.SubElement(metal,'metalness').text='0'
            ET.SubElement(metal,'roughness').text='1'
        self.add_model('pso_reference_labels',ET.tostring(root,encoding='unicode'),dict(kind='labels',points=[i['point'] for i in self.labels]))
        self.manifest['labels']=self.labels

    def verify_scene(self):
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.scene_pb2 import Scene
        from google.protobuf.text_format import Parse
        deadline=time.monotonic()+5
        while True:
            body=self.sim.request('scene/info',Empty(),reply='Scene')
            scene=Parse(body,Scene());by_name={m.name:m for m in scene.model}
            if all(name in by_name for name in self.models):break
            if time.monotonic()>deadline:raise RuntimeError('Overlay missing from Gazebo Scene after 5 s')
            time.sleep(.1)
        (self.sim.output/'overlay_scene.pbtxt').write_text(body)
        report=[]
        for item in self.manifest['models']:
            model=by_name.get(item['name'])
            if model is None:raise RuntimeError('Overlay missing from Gazebo Scene: '+item['name'])
            expected=ET.parse(self.sim.output/(item['name']+'.sdf')).getroot().find('model/link')
            actual={v.name.split('::')[-1]:v for link in model.link for v in link.visual}
            for visual in expected.findall('visual'):
                found=actual.get(visual.get('name'))
                if found is None:raise RuntimeError('Missing visual: '+visual.get('name'))
                xyz=list(map(float,visual.findtext('pose').split()[:3]))
                if not np.allclose([found.pose.position.x,found.pose.position.y,found.pose.position.z],xyz,atol=1e-6):
                    raise RuntimeError('Overlay visual coordinate mismatch')
                from gz.math7 import Quaterniond
                q=Quaterniond(*map(float,visual.findtext('pose').split()[3:]))
                expected_q=np.array([q.w(),q.x(),q.y(),q.z()])
                got_q=np.array([found.pose.orientation.w,found.pose.orientation.x,
                                found.pose.orientation.y,found.pose.orientation.z])
                if not (np.allclose(got_q,expected_q,atol=1e-6) or np.allclose(got_q,-expected_q,atol=1e-6)):
                    raise RuntimeError('Overlay visual rotation mismatch')
                box=visual.findtext('geometry/box/size')
                if box is not None:
                    size=found.geometry.box.size
                    if not np.allclose([size.x,size.y,size.z],list(map(float,box.split())),atol=1e-6):
                        raise RuntimeError('Overlay segment dimensions mismatch')
            if any(link.collision for link in model.link):raise RuntimeError('Overlay unexpectedly contains collision geometry')
            report.append(dict(name=item['name'],visuals=len(actual),coordinates_verified=True,collisions=0))
        self.manifest['scene_verification']=report

    def track(self,point,source):
        if not self.args.show_actual_track:return
        point=list(map(float,point));now=time.monotonic()
        if self.points and np.linalg.norm(np.array(point)-self.points[-1])<.08:return
        if now-self.last_update<.3:return
        self.last_update=now;self.points.append(point)
        # Bound rendering cost; store the full decimated measurements on disk.
        with (self.sim.output/'actual_track.jsonl').open('a') as file:
            file.write(json.dumps(dict(point=point,source=source,algorithm=self.current))+'\n')
        if self.native:
            from gz.msgs10.marker_pb2 import Marker
            from gz.msgs10.marker_v_pb2 import Marker_V
            m=self.marker(100000,Marker.LINE_STRIP,COLORS['actual'])
            # MarkerManager scales the entire visual, including its coordinates.
            # Keep unit scale so the measured ENU trail remains physically aligned.
            m.scale.x=m.scale.y=m.scale.z=1.
            points=self.points[::max(1,(len(self.points)+1498)//1499)]
            for p in [*points,self.points[-1]]:
                q=m.point.add();q.x,q.y,q.z=p
            self.sim.request('/marker_array',Marker_V(marker=[m]))
            self.last_track_marker=m

    def save(self):
        (self.sim.output/'overlay.json').write_text(json.dumps(self.manifest,indent=2)+'\n')

    def close(self):
        from gz.msgs10.entity_pb2 import Entity
        if self.native:
            from gz.msgs10.marker_pb2 import Marker
            from gz.msgs10.marker_v_pb2 import Marker_V
            from gz.msgs10.empty_pb2 import Empty
            body=self.sim.request('/marker/list',Empty(),reply='Marker_V')
            (self.sim.output/'actual_marker_list.pbtxt').write_text(body)
            if self.points:
                from google.protobuf.text_format import MessageToString,Parse
                listing=Parse(body,Marker_V())
                if not any(m.ns=='pso_comparison' and m.id==100000 for m in listing.marker):
                    raise RuntimeError('Measured trail absent from GUI MarkerManager')
                (self.sim.output/'actual_marker_sent.pbtxt').write_text(MessageToString(self.last_track_marker))
                self.manifest['actual_track']=dict(source='measured',samples=len(self.points),
                    gui_marker_present=True,unit_scale=True)
            self.sim.request('/marker_array',Marker_V(marker=[Marker(ns='pso_comparison',action=Marker.DELETE_ALL)]))
        for name in self.models:self.sim.request('remove',Entity(name=name,type=Entity.MODEL))
        self.manifest['cleanup']='removed';self.save();self.sim.overlay=None


def preview(sim,args,routes,environment,current=None):
    overlay=PathOverlay(sim,routes,environment,args,current)
    print('Overlay ready: CYAN Standard, MAGENTA Enhanced, GREEN A, YELLOW B, RED collision, WHITE measured',flush=True)
    time.sleep(args.preview_seconds)
    if args.gui and args.screenshots:
        from .screenshot import capture
        capture(sim.output/'planned_comparison.png',owner_pid=sim.gui_process.pid)
    return overlay
