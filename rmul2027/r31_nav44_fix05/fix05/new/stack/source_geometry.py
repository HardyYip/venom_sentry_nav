#!/usr/bin/env python3
"""Reconstruct valid free-space endpoints and their physical origins from actual raw scans."""
import argparse
from pathlib import Path
import json
import sqlite3
import struct
import math
import sys

import numpy as np
import yaml
from rclpy.serialization import deserialize_message,serialize_message
from rclpy.time import Time
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,PointCloud2,PointField

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT))
from near_obstacle_source import CADMask,NearGeometry,TimedHistory,rotate_z,stamp_ns

mount=yaml.safe_load((ROOT/"mount.yaml").read_text())
geometry=NearGeometry(mount,CADMask(ROOT/"cad_self_mask.json"))


def heading(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def intersections_numpy(start,end,layers):
    """True if segment overlaps a CAD convex horizontal section."""
    delta=end-start
    result=np.zeros(len(start),dtype=bool)
    for lo,hi,planes in layers:
        # Each section is the intersection of the XY half-spaces and Z bounds.
        lower=np.zeros(len(start));upper=np.ones(len(start))
        possible=np.ones(len(start),dtype=bool)
        normals=np.column_stack((planes[:,:2],np.zeros(len(planes))))
        normals=np.vstack((normals,[0.,0.,-1.],[0.,0.,1.]))
        offsets=np.r_[planes[:,2],lo,-hi]
        for normal,offset in zip(normals,offsets):
            value=start@normal+offset
            slope=delta@normal
            positive=slope>1e-12;negative=slope< -1e-12
            crossing=np.divide(-value,slope,out=np.zeros(len(start)),where=positive|negative)
            upper=np.where(positive,np.minimum(upper,crossing),upper)
            lower=np.where(negative,np.maximum(lower,crossing),lower)
            possible&=(positive|negative|(value<=1e-6))
        result|=possible&(lower<=upper)
    return result


# Exact native half-space intersection, used at the live 10 Hz rate.
# Pure NumPy remains available for the independent geometry regression.
import ctypes

_intersections_native = None
try:
    _intersections_native = ctypes.CDLL(str(ROOT/"intersections_fast.so"))
    _intersections_native.rmul_intersections_fast.argtypes = [
        ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
        ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_void_p]
    _intersections_native.rmul_intersections_fast.restype = None
except OSError:
    _intersections_native = None
_packed_layers = {}

def intersections(start,end,layers):
    if _intersections_native is None:
        return intersections_numpy(start,end,layers)
    if not len(start):
        return np.zeros(0,dtype=bool)
    if not isinstance(start,np.ndarray) or not isinstance(end,np.ndarray) or start.shape!=end.shape or start.ndim!=2 or start.shape[1]!=3:
        raise ValueError("intersection endpoints must be equal Nx3 arrays")
    packed=_packed_layers.get(id(layers))
    if packed is None or packed[0] is not layers:
        normals=[];offsets=[];counts=[]
        for lo,hi,planes in layers:
            n=np.column_stack((planes[:,:2],np.zeros(len(planes))))
            normals.append(np.vstack((n,[0.,0.,-1.],[0.,0.,1.])))
            offsets.append(np.r_[planes[:,2],lo,-hi])
            counts.append(len(planes)+2)
        packed=(layers,np.ascontiguousarray(np.concatenate(normals),dtype=np.float64),
                np.ascontiguousarray(np.concatenate(offsets),dtype=np.float64),
                np.ascontiguousarray(counts,dtype=np.int32))
        _packed_layers[id(layers)]=packed
    _,normals,offsets,counts=packed
    source=np.ascontiguousarray(start,dtype=np.float64)
    target=np.ascontiguousarray(end,dtype=np.float64)
    result=np.zeros(len(source),dtype=np.uint8)
    _intersections_native.rmul_intersections_fast(len(source),source.ctypes.data,target.ctypes.data,
        normals.ctypes.data,offsets.ctypes.data,counts.ctypes.data,len(counts),result.ctypes.data)
    return result.view(np.bool_)


def raw_arrays(data):
    en="<" if data[1]&1 else ">"
    n=struct.unpack_from(en+"I",data,12)[0]
    a=(16+n-4+7)//8*8+4
    base,count=struct.unpack_from(en+"QI",data,a)
    xyz=np.ndarray((count,3),dtype=en+"f4",buffer=data,offset=a+24,strides=(20,4)).astype(float)
    offsets=np.ndarray((count,),dtype=en+"u4",buffer=data,offset=a+20,strides=(20,)).astype(np.int64)
    tags=np.ndarray((count,),dtype="u1",buffer=data,offset=a+37,strides=(20,))
    lines=np.ndarray((count,),dtype="u1",buffer=data,offset=a+38,strides=(20,))
    return base,xyz,offsets,tags,lines


def cloud(stamp,rays):
    msg=PointCloud2()
    msg.header.stamp=Time(nanoseconds=int(stamp)).to_msg()
    msg.header.frame_id="odom"
    msg.height=1
    msg.width=len(rays)
    msg.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,n in enumerate(("x","y","z","origin_x","origin_y","origin_z"))]
    msg.is_bigendian=False;msg.point_step=24;msg.row_step=24*len(rays);msg.is_dense=True
    msg.data=np.ascontiguousarray(rays,dtype="<f4").tobytes()
    return msg


def history(db,topic,ident,kind):
    history=[]
    for arrival,data in db.execute("select timestamp,data from messages where topic_id=? order by timestamp",(ident,)):
        msg=deserialize_message(data,kind)
        if kind is Odometry:
            p=msg.pose.pose.position;v=[p.x,p.y,heading(msg.pose.pose.orientation)]
        else:
            name=mount["yaw_feedback"]["joint_name"]
            if name not in msg.name:continue
            v=[mount["yaw_feedback"]["encoder_sign"]*(float(msg.position[msg.name.index(name)])-mount["yaw_feedback"]["encoder_zero_rad"])]
        t=stamp_ns(msg.header.stamp)
        if not history or t>history[-1][0]:history.append((t,v,arrival))
    if len(history)<2:raise RuntimeError("Insufficient "+topic)
    out=TimedHistory(150_000_000,2 if kind is Odometry else 0,len(history)+1)
    for t,v,_ in history:out.append(t,v)
    return out,np.array([a[0] for a in history],dtype=np.int64),np.array([a[2] for a in history],dtype=np.int64)


def run(bag,out):
    db=sqlite3.connect(bag.resolve().as_uri()+"?mode=ro",uri=True)
    topics={n:i for i,n in db.execute("select id,name from topics")}
    poses,pt,pa=history(db,"odom",topics["/rmul_demo/odometry"],Odometry)
    yaws,yt,ya=history(db,"yaw",topics["/joint_states"],JointState)
    out.parent.mkdir(parents=True,exist_ok=True)
    result=sqlite3.connect(out)
    result.execute("create table rays(arrival_ns integer,stamp_ns integer,count integer,data blob)")
    stats={"raw_frames":0,"frames_published":0,"valid_range_tag":0,"aligned":0,"endpoint_filtered":0,
           "self_occluded":0,"rays":0,"stale_frames":0,"empty_frames":0}
    try:
        for arrival,data in db.execute("select timestamp,data from messages where topic_id=? order by timestamp",(topics["/livox/lidar"],)):
            stats["raw_frames"]+=1
            base,points,offsets,tags,lines=raw_arrays(data)
            distance=np.linalg.norm(points,axis=1)
            # No synthetic no-return beams. A clearing ray requires a high-confidence
            # measured surface return beyond the empirically observed short echoes.
            keep=(distance>=.25)&(distance<=5.)&((tags&0x3f)==0)&(lines<4)&(offsets<=200_000_000)&np.isfinite(points).all(axis=1)
            stats["valid_range_tag"]+=int(keep.sum())
            points=points[keep];stamps=base+offsets[keep];distance=distance[keep]
            if not len(stamps):continue
            pose,pv=poses.interpolate(stamps)
            yaw,yv=yaws.interpolate(stamps)
            valid=pv&yv
            stats["aligned"]+=int(valid.sum())
            if not np.any(valid):continue
            points=points[valid];stamps=stamps[valid];pose=pose[valid];yaw=yaw[valid,0];distance=distance[valid]
            chassis,gimbal=geometry.link_coordinates(points,yaw)
            origin_chassis,origin_gimbal=geometry.link_coordinates(np.zeros_like(points),yaw)
            own=geometry.mask.inside(chassis,"chassis")|geometry.mask.inside(gimbal,"gimbal_yaw")
            clutter=geometry.measured_gimbal_clutter(points,yaw)
            good=(~own)&(~clutter)&(np.linalg.norm(chassis[:,:2],axis=1)>.30)&(chassis[:,2]>=-.10)&(chassis[:,2]<=geometry.max_height)
            stats["endpoint_filtered"]+=int((~good).sum())
            chassis=chassis[good];gimbal=gimbal[good];origin_chassis=origin_chassis[good];origin_gimbal=origin_gimbal[good]
            stamps=stamps[good];pose=pose[good];distance=distance[good]
            if not len(stamps):continue
            # Check only the free portion of the ray, excluding the first 10 cm
            # and the final 10 cm (the same configured Nav2 return margin).
            f=(.10/distance)[:,None]
            occluded=intersections(origin_chassis+(chassis-origin_chassis)*f,
                                   chassis-(chassis-origin_chassis)*f,geometry.mask.layers["chassis"])
            occluded|=intersections(origin_gimbal+(gimbal-origin_gimbal)*f,
                                    gimbal-(gimbal-origin_gimbal)*f,geometry.mask.layers["gimbal_yaw"])
            stats["self_occluded"]+=int(occluded.sum())
            free=~occluded
            if not np.any(free):continue
            stamps=stamps[free];pose=pose[free]
            endpoint=rotate_z(chassis[free],pose[:,2]);endpoint[:,:2]+=pose[:,:2]
            origin=rotate_z(origin_chassis[free],pose[:,2]);origin[:,:2]+=pose[:,:2]
            stamp=int(stamps.max())
            ri=min(np.searchsorted(pt,stamp),len(pt)-1);rj=min(np.searchsorted(yt,stamp),len(yt)-1)
            causal_arrival=int(max(arrival,pa[ri],ya[rj]))
            if causal_arrival-stamp>350_000_000:
                stats["stale_frames"]+=1;continue
            rays=np.column_stack((endpoint,origin))
            # Preserve one actual ray per fine endpoint/origin pair. Never use a centroid.
            keys=np.floor(rays/.025).astype(np.int32)
            _,index=np.unique(keys,axis=0,return_index=True)
            rays=rays[index]
            if not len(rays):
                stats["empty_frames"]+=1;continue
            result.execute("insert into rays values(?,?,?,?)",(causal_arrival,stamp,len(rays),serialize_message(cloud(stamp,rays))))
            stats["frames_published"]+=1;stats["rays"]+=len(rays)
        result.commit()
    finally:
        result.close();db.close()
    stats["bag"]=str(bag)
    stats["mean_rays_per_frame"]=stats["rays"]/max(stats["frames_published"],1)
    out.with_suffix(".json").write_text(json.dumps(stats,indent=2))
    print(json.dumps(stats),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("bag",type=Path)
    p.add_argument("out",type=Path)
    a=p.parse_args()
    if a.out.exists():raise FileExistsError(a.out)
    run(a.bag,a.out)
