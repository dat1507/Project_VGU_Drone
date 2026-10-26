"""Independent benchmark measurements and lattice A*; never seed/modify PSO."""
from collections import Counter
import heapq
from itertools import product
import math
import time
import xml.etree.ElementTree as ET
import numpy as np
from .geometry import FlightEnvironment,_pose
from .sdf_world import load_sdf


def collision_batches(env,paths,batch=512):
    return np.concatenate([env.collision_mask(paths[i:i+batch]) for i in range(0,len(paths),batch)])


def density_metrics(path,roi,resolution=.1,altitudes=(1.5,2.5,3.5,5.,6.5),radius=.6,margin=.25):
    world=load_sdf(path);lower,upper=np.array(roi,float)
    xs=np.arange(lower[0]+resolution/2,upper[0],resolution)
    ys=np.arange(lower[1]+resolution/2,upper[1],resolution)
    grid=np.array(np.meshgrid(xs,ys,indexing='ij')).reshape(2,-1).T
    occupied=np.zeros(len(grid),bool);types=Counter();heights=[];bottoms=[]
    for model in ET.parse(path).getroot().findall('world/model'):
        if model.findtext('static') not in ('true','1'):continue
        for link in model.findall('link'):
            for collision in link.findall('collision'):
                shape=collision.find('geometry')[0]
                if shape.tag=='plane':continue
                transform=_pose(model)@_pose(link)@_pose(collision)
                if not np.allclose(transform[2,:2],0,atol=1e-8):raise ValueError('Footprint metric currently supports yaw rotations only')
                local=(grid-transform[:2,3])@transform[:2,:2]
                if shape.tag=='box':
                    size=np.array(list(map(float,shape.findtext('size').split())))
                    hits=(abs(local)<=size[:2]/2).all(1);height=size[2]
                elif shape.tag=='cylinder':
                    r=float(shape.findtext('radius'));height=float(shape.findtext('length'));hits=(local**2).sum(1)<=r*r
                else:raise ValueError('Unreviewed footprint geometry: '+shape.tag)
                occupied|=hits;types[shape.tag]+=1;heights.append(float(height));bottoms.append(float(transform[2,3]-height/2))
    env=FlightEnvironment(world.boxes,lower+[radius+margin]*3,upper-[radius+margin]*3,radius,margin)
    free={}
    for z in altitudes:
        points=np.c_[grid,np.full(len(grid),z)]
        free[str(z)]=float((~collision_batches(env,np.repeat(points[:,None,:],2,axis=1))).mean())
    return dict(analysis_roi=[lower.tolist(),upper.tolist()],area_m2=float(np.prod((upper-lower)[:2])),
        obstacle_count=sum(types.values()),physical_shape_types=dict(types),
        obstacle_count_per_m2=sum(types.values())/float(np.prod((upper-lower)[:2])),
        footprint_union_ratio=float(occupied.mean()),raster_resolution_m=resolution,
        footprint_method='Cell-centre union of actual yaw-rotated box/cylinder projections; overhead footprints included',
        height_quantiles_m=np.quantile(heights,[0,.25,.5,.75,1]).tolist(),
        height_histogram_0_2_4_6_8=np.histogram(heights,bins=[0,2,4,6,8])[0].tolist(),
        suspended_obstacles=sum(b>.01 for b in bottoms),free_centre_fraction_by_altitude=free,
        free_space_method='Conservative inflated world AABBs, boundary/ground/declared-ceiling clearance; fractions are not connectivity proofs',
        radius_m=radius,margin_m=margin)


def establish_route(env,start,goal,resolution=.5,max_expansions=150000):
    began=time.perf_counter();start=np.asarray(start,float);goal=np.asarray(goal,float)
    if resolution<=0 or not math.isfinite(resolution):raise ValueError('Positive finite grid resolution required')
    if env.collision_mask([[start,start],[goal,goal]]).any():
        return dict(status='BLOCKED_COLLISION',reason='Endpoint intersects inflated geometry or search bounds',resolution_m=resolution)
    if not env.collision_mask([start,goal])[0]:
        return dict(status='ESTABLISHED',method='exact collision-free direct segment',resolution_m=resolution,path=[start.tolist(),goal.tolist()],length_m=float(np.linalg.norm(goal-start)),expanded=0)
    axes=[np.arange(a,b+1e-9,resolution) for a,b in zip(env.lower,env.upper)]
    shape=tuple(map(len,axes));points=np.stack(np.meshgrid(*axes,indexing='ij'),axis=-1)
    flat=points.reshape(-1,3)
    occupied=collision_batches(env,np.repeat(flat[:,None,:],2,axis=1)).reshape(shape)
    def connector(point):
        nearest=np.rint((point-env.lower)/resolution).astype(int)
        candidates=[]
        for offset in product(range(-2,3),repeat=3):
            index=tuple(nearest+offset)
            if any(i<0 or i>=s for i,s in zip(index,shape)) or occupied[index]:continue
            candidates.append((float(np.linalg.norm(points[index]-point)),index))
        for _,index in sorted(candidates):
            if not env.collision_mask([point,points[index]])[0]:return index
        return None
    source,target=connector(start),connector(goal)
    if source is None or target is None:
        return dict(status='NO_ROUTE_ESTABLISHED',reason='No safe endpoint connector on finite lattice; not an impossibility proof',resolution_m=resolution)
    queue=[(float(np.linalg.norm(points[source]-points[target])),0.,source)];cost={source:0.};parent={};expanded=0
    moves=[(axis,sign) for axis in range(3) for sign in (-1,1)]
    while queue and expanded<max_expansions:
        _,g,index=heapq.heappop(queue)
        if g>cost[index]+1e-9:continue
        if index==target:
            indices=[index]
            while index!=source:index=parent[index];indices.append(index)
            path=np.array([start,*[points[i] for i in reversed(indices)],goal])
            path=path[np.r_[True,np.linalg.norm(np.diff(path,axis=0),axis=1)>1e-10]]
            assert not env.collision_mask(path)[0],'A* path failed continuous segment certificate'
            return dict(status='ESTABLISHED',method='6-neighbour 3D A* with full-segment collision checks; not used to initialize PSO',
                resolution_m=resolution,expanded=expanded,path=path.tolist(),length_m=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum()),runtime_s=time.perf_counter()-began)
        expanded+=1
        for axis,sign in moves:
            neighbour=list(index);neighbour[axis]+=sign;neighbour=tuple(neighbour)
            if any(i<0 or i>=s for i,s in zip(neighbour,shape)) or occupied[neighbour]:continue
            new=g+resolution
            if new>=cost.get(neighbour,float('inf'))-1e-9:continue
            if env.collision_mask([points[index],points[neighbour]])[0]:continue
            parent[neighbour]=index;cost[neighbour]=new
            heapq.heappush(queue,(new+float(np.linalg.norm(points[neighbour]-points[target])),new,neighbour))
    return dict(status='NO_ROUTE_ESTABLISHED',reason='Finite lattice/search budget exhausted; not mathematical impossibility',
                resolution_m=resolution,expanded=expanded,runtime_s=time.perf_counter()-began)
