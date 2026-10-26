"""General static-world adapter using installed libsdformat frame semantics.

Research warehouse geometry.py remains unchanged for legacy callers. Primitive
collisions are conservatively enclosed in world AABBs, then sphere-inflated.
Unknown collision geometry and moving obstacles fail closed.
"""
from dataclasses import dataclass, field
from pathlib import Path
import hashlib
from itertools import product
import os
import struct
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import AABB, FlightEnvironment, vector


@dataclass
class SDFWorld:
    name: str
    source: str
    sha256: str
    boxes: tuple
    floor_z: float | None
    diagnostics: list = field(default_factory=list)
    resources: dict = field(default_factory=dict)
    vehicle_names: list = field(default_factory=list)
    geometry_types: dict = field(default_factory=dict)

    def environment(self, start, goal, radius=.6, margin=.25, bounds=None):
        points = np.array([vector(start),vector(goal)])
        pad=radius+margin
        if self.floor_z is not None and np.min(points[:,2]) <= self.floor_z+pad:
            raise ValueError('A/B model origins must clear floor + radius + margin')
        if bounds is None:
            low=points.min(0)-5.;high=points.max(0)+5.
            if self.floor_z is not None:low[2]=max(low[2],self.floor_z+pad+.001)
            walls={b.name.split('::')[0]:b for b in self.boxes if b.name.startswith('wall_')}
            if all(n in walls for n in ('wall_west','wall_south','wall_east','wall_north')):
                low[:2]=[walls['wall_west'].upper[0]+pad,walls['wall_south'].upper[1]+pad]
                high[:2]=[walls['wall_east'].lower[0]-pad,walls['wall_north'].lower[1]-pad]
        else:
            low,high=np.asarray(bounds,float).reshape(2,3)
            if self.floor_z is not None and low[2] <= self.floor_z+pad:
                raise ValueError('Bounds must clear inflated floor')
        return FlightEnvironment(self.boxes,low,high,radius,margin)


def xyz(v):return np.array([v.x(),v.y(),v.z()])


def mesh_vertices(path):
    if path.suffix.lower()=='.obj':
        return np.array([[float(v) for v in line.split()[1:4]] for line in path.read_text().splitlines() if line.startswith('v ')])
    if path.suffix.lower()=='.stl':
        raw=path.read_bytes()
        if len(raw)>=84 and 84+50*struct.unpack_from('<I',raw,80)[0]==len(raw):
            return np.array([struct.unpack_from('<3f',raw,i+j) for i in range(84,len(raw),50) for j in (12,24,36)])
        return np.array([[float(v) for v in line.split()[1:4]] for line in raw.decode().splitlines() if line.strip().startswith('vertex ')])
    raise ValueError(f'Unsupported mesh {path}; convert collision mesh to OBJ/STL or primitives')


def load_sdf(path, resource_paths=()):
    import sdformat14 as sdf
    from gz.math7 import Pose3d, Vector3d
    path=Path(path).resolve()
    raw=path.read_bytes()
    xml=ET.fromstring(raw)
    if xml.tag!='sdf' or len(xml.findall('world'))!=1:raise ValueError('Expected SDF containing exactly one world')
    wx=xml.find('world')
    orientation=wx.findtext('spherical_coordinates/world_frame_orientation','ENU')
    heading=float(wx.findtext('spherical_coordinates/heading_deg','0'))
    if orientation!='ENU' or heading!=0:raise ValueError('Only zero-heading ENU worlds supported')
    search=[path.parent,*map(Path,resource_paths),*map(Path,filter(None,os.environ.get('GZ_SIM_RESOURCE_PATH','').split(os.pathsep))),
            Path(os.environ.get('PSO_PX4_ROOT',str(Path.home()/'PX4-Autopilot')))/'Tools/simulation/gz/models']
    resources={};resource_notes=[]
    def find(uri,base=None):
        suffix=uri.removeprefix('model://').removeprefix('file://')
        candidates=[Path(suffix)] if Path(suffix).is_absolute() else [p/suffix for p in ([base] if base else [])+search]
        for candidate in candidates:
            if candidate.is_dir():candidate=candidate/'model.sdf'
            if candidate.is_file():
                resources[str(candidate.resolve())]=hashlib.sha256(candidate.read_bytes()).hexdigest()
                return str(candidate.resolve())
        return ''
    # libsdformat can retain unresolved render resources. Reject these before
    # launching Gazebo, including transitive includes and visual-only meshes.
    visited=set()
    def resources_in(document,base):
        legacy_scripts={id(e) for e in document.findall('.//material/script/uri')}
        for element in document.findall('.//uri'):
            uri=(element.text or '').strip()
            resolved=find(uri,base)
            if not resolved:
                if id(element) in legacy_scripts:
                    resource_notes.append(f'Unresolved legacy material script (not collision geometry): {uri} in {base}; Harmonic uses SDF material colors')
                    continue
                raise ValueError(f'Unresolved SDF resource: {uri!r} referenced from {base}')
            asset=Path(resolved)
            if asset.suffix.lower()=='.sdf' and resolved not in visited:
                visited.add(resolved);resources_in(ET.parse(asset).getroot(),asset.parent)
    resources_in(xml,path.parent)
    cfg=sdf.ParserConfig();cfg.set_find_callback(find)
    root=sdf.Root();root.load(str(path),cfg)
    world=root.world_by_index(0)
    if world.actor_count():raise ValueError('Animated actors are unsupported planning obstacles')
    gravity=xyz(world.gravity())
    if not np.isfinite(gravity).all() or abs(gravity[0])+abs(gravity[1])>1e-7 or gravity[2]>=0:
        raise ValueError('World requires gravity aligned with ENU -Z')
    boxes=[];floors=[];notes=list(resource_notes);vehicles=[];types={}
    def walk(m,parent=Pose3d(),prefix='',inherited=False):
        name=prefix+m.name();pose=parent*m.semantic_pose().resolve()
        if m.name() in ('x500','x500_0') and not m.static():
            vehicles.append(name);notes.append(f'Excluded execution vehicle: {name}');return
        static=inherited or m.static()
        if not static:raise ValueError(f'Unsupported moving obstacle: {name}')
        if m.plugins():raise ValueError(f'Obstacle model plugins are unsupported (may move geometry): {name}')
        if any(str(m.joint_by_index(i).type()).split('.')[-1]!='FIXED' for i in range(m.joint_count())):
            raise ValueError(f'Unsupported articulated obstacle: {name}')
        for i in range(m.link_count()):
            link=m.link_by_index(i);lp=pose*link.semantic_pose().resolve()
            for j in range(link.collision_count()):
                c=link.collision_by_index(j);cp=lp*c.semantic_pose().resolve();g=c.geometry()
                kind=str(g.type()).split('.')[-1].lower();types[kind]=types.get(kind,0)+1
                rotation=np.column_stack([xyz(cp.rot().rotate_vector(Vector3d(*v))) for v in np.eye(3)])
                position=xyz(cp.pos());label=name+'::'+link.name()+'::'+c.name()
                if g.box_shape() is not None:
                    size=xyz(g.box_shape().size());vertices=np.array(list(product(*[[-s/2,s/2] for s in size])))
                elif g.sphere_shape() is not None:
                    size=np.repeat(2*g.sphere_shape().radius(),3);vertices=np.array(list(product(*[[-s/2,s/2] for s in size])))
                    notes.append(f'{label}: sphere conservatively enclosed in AABB')
                elif g.cylinder_shape() is not None:
                    shape=g.cylinder_shape();size=np.array([2*shape.radius(),2*shape.radius(),shape.length()])
                    vertices=np.array(list(product(*[[-s/2,s/2] for s in size])))
                    notes.append(f'{label}: cylinder conservatively enclosed in AABB')
                elif g.plane_shape() is not None:
                    normal=rotation@xyz(g.plane_shape().normal())
                    if not np.allclose(normal,[0,0,1]):raise ValueError(f'Unsupported non-floor plane: {label}')
                    floors.append(float(position[2]));continue
                elif g.mesh_shape() is not None:
                    mesh=g.mesh_shape();resolved=find(mesh.uri(),Path(g.mesh_shape().file_path()).parent if hasattr(g.mesh_shape(),'file_path') else path.parent)
                    if not resolved:raise ValueError(f'Unresolved collision mesh: {mesh.uri()}')
                    if mesh.submesh():raise ValueError('Mesh submesh selection is unsupported')
                    vertices=mesh_vertices(Path(resolved))*xyz(mesh.scale())
                    size=np.ptp(vertices,axis=0);notes.append(f'{label}: mesh enclosed in transformed AABB')
                else:raise ValueError(f'Unsupported collision shape {g.type()} in {label}')
                if np.any(size<=0) or not np.isfinite(vertices).all():raise ValueError(f'Invalid collision dimensions: {label}')
                coords=vertices@rotation.T+position
                boxes.append(AABB(label,tuple(coords.min(0)),tuple(coords.max(0))))
        for i in range(m.model_count()):walk(m.model_by_index(i),pose,name+'::',static)
    for i in range(world.model_count()):walk(world.model_by_index(i))
    if floors and not np.allclose(floors,floors[0]):raise ValueError('Multiple floor elevations are unsupported for spawn/landing')
    notes.append('All primitive and mesh obstacles use conservative world AABBs; touching counts as collision')
    notes.append('World bounds are not defined by SDF: default planner search region is endpoint extrema +/-5 m, clipped to floor and recognized enclosing walls; use --bounds explicitly')
    notes.append('Visual-only geometry is not an obstacle. Custom world plugins that move geometry are unsupported; inspect them before use. Obstacle model plugins are rejected')
    notes.append('Only local resources are resolved; included model directories must provide model.sdf. Remote Fuel resources must be downloaded and supplied with --resource-path')
    return SDFWorld(world.name(),str(path),hashlib.sha256(raw).hexdigest(),tuple(boxes),max(floors) if floors else None,notes,resources,vehicles,types)


def inspect_world(path,resource_paths=()):
    report=dict(sdf_file=str(Path(path).resolve()),world_name=None,usable_for_replay=False,
                resource_resolution_errors=[],validation_errors=[],coordinate_frame='Gazebo world ENU, metres, Z up',
                physical_world_bounds=None)
    try:
        xml=ET.parse(path).getroot();wx=xml.find('world')
        if wx is not None:report['world_name']=wx.get('name')
        report['source_geometry_types']=sorted({child.tag for g in xml.findall('.//geometry') for child in g})
        world=load_sdf(path,resource_paths)
        report.update(world_name=world.name,usable_for_replay=True,geometry_types=world.geometry_types,
            static_obstacles=[dict(name=b.name,lower=b.lower,upper=b.upper) for b in world.boxes],
            static_obstacle_count=len(world.boxes),floor_z=world.floor_z,sha256=world.sha256,
            resources=world.resources,excluded_execution_vehicles=world.vehicle_names,
            limitations=world.diagnostics,
            px4_setup=dict(horizontal_floor_available=world.floor_z is not None,
                requires='doctor --px4, x500 assets, supported floor, collision-free spawn/takeoff and goal/landing columns; runtime copy adds sensor plugins and georeference'))
    except Exception as exc:
        message=f'{type(exc).__name__}: {exc}';report['validation_errors'].append(message)
        if 'resource' in message.lower() or 'mesh' in message.lower():report['resource_resolution_errors'].append(message)
    return report
