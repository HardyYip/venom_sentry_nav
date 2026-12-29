#!/usr/bin/env python3
"""Generate synchronized marking and measured free rays from a single MID360 scan."""
from collections import deque
from pathlib import Path
import argparse
import json
import os
import sqlite3
import struct
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message, serialize_message
from rclpy.time import Time
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_msgs.msg import String
from near_obstacle_source import TimedHistory, rotate_z, stamp_ns
from source_geometry import mount, geometry, intersections, heading, history
from geometry_filter import unique_first_rows
from weak_signature import recurring

HIT, FREE, NEAR, PROTECT, NO_RETURN, WEAK_NEAR = 1, 2, 4, 8, 16, 32
UPPER_RETURN=64
PAIR_NS=10_000_000
MAX_AGE = 350_000_000
MAX_TAIL_NS = 5_000_000
RADIUS = float(mount["robot_radius_m"])


def raw_scan(data):
    if len(data) < 36:
        return None
    endian = "<" if data[1] & 1 else ">"
    sec, ns, length = struct.unpack_from(endian+"iII", data, 4)
    header_end = 16+length
    if header_end > len(data) or data[16:header_end] != b"livox_frame\x00":
        return None
    aligned = (header_end-4+7)//8*8+4
    if len(data) < aligned+20:
        return None
    base,count = struct.unpack_from(endian+"QI",data,aligned)
    sequence = struct.unpack_from(endian+"I",data,aligned+16)[0]
    start = aligned+20
    if count != sequence or base != sec*1_000_000_000+ns or not count:
        return None
    if len(data) < start+(count-1)*20+19:
        return None
    offsets = np.ndarray((count,),dtype=endian+"u4",buffer=data,offset=start,strides=(20,)).astype(np.int64)
    points = np.ndarray((count,3),dtype=endian+"f4",buffer=data,offset=start+4,strides=(20,4)).astype(float)
    tags = np.ndarray((count,),dtype="u1",buffer=data,offset=start+17,strides=(20,))
    lines = np.ndarray((count,),dtype="u1",buffer=data,offset=start+18,strides=(20,))
    range_ = np.linalg.norm(points,axis=1)
    valid = (lines<4)&(offsets<=200_000_000)&np.isfinite(points).all(axis=1)
    high = (tags&0x3f)==0
    near_tag = ((tags&0x30)==0)|((tags&0x30)==0x10)
    near_range=(range_>.10)&(range_<=.60)
    near=np.zeros(count,dtype=np.uint8)
    near[near_range&near_tag]=1
    # 0x20 is the MID360 low confidence 'other' field. The measured near
    # cone returns this exact tag on all four lines. It must meet spatial
    # and multi-line support, so it is never a clearing ray.
    weak=near_range&(tags==0x20)&(lines<4)
    near[weak]=2+lines[weak]
    keep = valid&(range_<=5.)&((high&(range_>.25))|(near>0))
    return base,int(base+offsets[valid].max()) if valid.any() else base,points[keep],base+offsets[keep],high[keep],near[keep]


def supported_near_clusters(chassis, near_codes, candidates):
    """Local four-line support for MID360 0x20 close returns.

    A broad connected component can absorb isolated low-confidence ghost
    returns through a neighboring object. Require support around each
    individual endpoint, with the measured cone's four laser lines.
    """
    from scipy.spatial import cKDTree
    ids=np.flatnonzero(candidates)
    selected=np.zeros(len(chassis),dtype=bool)
    if len(ids)<18:
        return selected
    points=chassis[ids]
    keys=np.floor(points/np.array([.05,.05,.0625])).astype(np.int32)
    codes=near_codes[ids]
    neighbors=cKDTree(points).query_ball_point(points,.06)
    for index,group in enumerate(neighbors):
        if len(group)>=18 and len(set(codes[group]))==4 and len(set(map(tuple,keys[group])))>=3:
            selected[ids[index]]=True
    return selected


def supported_vertical_near_clusters(chassis, near_codes, candidates):
    """Retain vertically extended weak echoes that survive the self masks.

    The MID cone can have few returns per three-dimensional neighborhood even
    though its vertical surface is observed in every scan. Require local XY
    support, height span, two physical lines, and returns well above the
    measured low-height clutter lobes. Low points alone cannot seed a mask.
    """
    from scipy.spatial import cKDTree
    ids = np.flatnonzero(candidates)
    selected = np.zeros(len(chassis), dtype=bool)
    if len(ids) < 8:
        return selected
    points = chassis[ids]
    codes = near_codes[ids]
    groups = cKDTree(points[:, :2]).query_ball_point(points[:, :2], .10)
    for index, group in enumerate(groups):
        heights = points[group, 2]
        if (len(group) >= 8 and len(set(codes[group])) >= 2
                and heights.max() >= .23 and np.ptp(heights) >= .10):
            selected[ids[index]] = True
    return selected


def bounded_scan_cutoff(end,stamps,pose_latest,yaw_latest):
    """Use only measured, bracketed returns; never extrapolate a pose.

    Real MID360/Point-LIO frames have a sub-5ms final-sample stamp
    difference. Waiting for the next 10Hz pose for this tiny tail delays
    the entire observed scan. The retained portion must be >=95%.
    """
    cutoff=min(end,pose_latest,yaw_latest)
    if end-cutoff>MAX_TAIL_NS:
        return None
    keep=stamps<=cutoff
    if len(stamps)==0 or int(keep.sum())<.95*len(stamps):
        return None
    return cutoff,keep


def evidence(scan,stamps,high,near,poses,yaws):
    if not len(scan):
        return np.empty((0,7)),0
    pos,pv=poses.interpolate(stamps)
    pan,yv=yaws.interpolate(stamps)
    covered=pv&yv
    if not covered.all():
        # Never treat a partially time-aligned scan as complete free evidence.
        return None,int(covered.sum())
    pan=pan[:,0]
    chassis,gimbal=geometry.link_coordinates(scan,pan)
    origin_chassis,origin_gimbal=geometry.ray_origins(pan)
    own=geometry.mask.inside(chassis,"chassis")|geometry.mask.inside(gimbal,"gimbal_yaw")
    clutter=geometry.measured_gimbal_clutter(scan,pan,chassis)
    # The optical origin is offset from the chassis centre. Treat newly
    # admitted short beams as marking-only beyond the measured footprint.
    # They must clear both CAD masks; never extend clearing inside .25 m.
    short=np.einsum('ij,ij->i',scan,scan)<=.25**2
    outside=np.einsum('ij,ij->i',chassis[:,:2],chassis[:,:2])>RADIUS**2
    external=~own&~clutter&(~short|outside)
    if np.any(short & external):
        idx=np.flatnonzero(short & external)
        a,b=origin_chassis[idx],chassis[idx]
        c,d=origin_gimbal[idx],gimbal[idx]
        frac=(.10/np.linalg.norm(scan[idx],axis=1))[:,None]
        blocked=intersections(a+(b-a)*frac,b,geometry.mask.layers["chassis"])
        blocked|=intersections(c+(d-c)*frac,d,geometry.mask.layers["gimbal_yaw"])
        external[idx[blocked]]=False
    height=(chassis[:,2]>=.06)&(chassis[:,2]<=geometry.max_height)
    near_mark=(near==1)&external&height
    weak_candidates=(near>=2)&external&height
    weak_ids=np.flatnonzero(weak_candidates)
    weak_candidates[weak_ids]&=~geometry.measured_weak_near_clutter(scan[weak_ids],chassis[weak_ids])
    # A repeated low-confidence lobe cannot seed a new obstacle by itself.
    # Independent structure in this scan can still validate the object.
    recurring_weak=recurring(scan,near,np.flatnonzero(weak_candidates))
    independent=weak_candidates & ~recurring_weak
    weak_near=supported_near_clusters(chassis,near,independent)
    # A vertical return outside the configured chassis radius can seed
    # additional occupied evidence, never a free ray.
    vertical_candidates = independent & (np.linalg.norm(chassis[:, :2], axis=1) > RADIUS)
    weak_near |= supported_vertical_near_clusters(chassis, near, vertical_candidates)
    ray_valid=high&external&~short&(np.linalg.norm(chassis[:,:2],axis=1)>RADIUS)&(chassis[:,2]>=-.10)&(chassis[:,2]<=geometry.max_height)
    # The obstacle height clips markings, not the measured path to a
    # higher background. Only steep, genuine returns can cross a high
    # near-field voxel. No missing or weak ray may use this channel.
    upper=high & external & ~short & (chassis[:,2]>geometry.max_height)
    upper &= (chassis[:,2]-origin_chassis[:,2]) > .25*np.linalg.norm(scan,axis=1)
    ray_ids=np.flatnonzero(ray_valid | upper)
    if len(ray_ids):
        distance=np.linalg.norm(scan[ray_ids],axis=1)
        f=(.10/distance)[:,None]
        a=origin_chassis[ray_ids]; b=chassis[ray_ids]
        c=origin_gimbal[ray_ids]; d=gimbal[ray_ids]
        blocked=intersections(a+(b-a)*f,b-(b-a)*f,geometry.mask.layers["chassis"])
        blocked|=intersections(c+(d-c)*f,d-(d-c)*f,geometry.mask.layers["gimbal_yaw"])
        ray_valid[ray_ids[blocked]]=False
        upper[ray_ids[blocked]]=False
    flags=FREE*ray_valid.astype(np.uint8)
    flags[(ray_valid&height)|near_mark]|=HIT
    flags[near_mark]|=NEAR
    flags[weak_near]|=HIT|WEAK_NEAR
    if recurring_weak.any():
        # Only veto a free vote if the original near detector would have
        # accepted this return. Unqualified clutter must not block clearing.
        original=supported_near_clusters(chassis,near,weak_candidates)
        original |= supported_vertical_near_clusters(chassis,near,weak_candidates & outside)
        flags[original & (flags==0)] = PROTECT
    flags[upper]=UPPER_RETURN
    chosen=flags>0
    if not chosen.any():
        return np.empty((0,7)),len(scan)
    endpoint=rotate_z(chassis[chosen],pos[chosen,2]);endpoint[:,:2]+=pos[chosen,:2]
    origin=rotate_z(origin_chassis[chosen],pos[chosen,2]);origin[:,:2]+=pos[chosen,:2]
    rays=np.column_stack((endpoint,origin,flags[chosen]))
    keys=np.column_stack((np.floor(rays[:,:6]/.025).astype(np.int32),flags[chosen]))
    first=unique_first_rows(keys)
    return rays[first],len(scan)


def absence_rays(raw, poses, yaws, cutoff=None):
    """Measured native zero-depth bearings, only when the source frame is paired.

    Keep endpoints separate from genuine free rays. A missing echo is weak
    negative evidence with a short range, subject to CAD and ground checks.
    """
    # The raw-wire schema is the existing Livox CustomMsg. Its x/y/z fields
    # on this separate topic are unit directions, not positions.
    if len(raw)<36:
        return None
    endian="<" if raw[1]&1 else ">"
    sec,ns,length=struct.unpack_from(endian+"iII",raw,4)
    header_end=16+length
    if header_end>len(raw) or raw[16:header_end]!=b"livox_frame\x00":
        return None
    aligned=(header_end-4+7)//8*8+4
    if len(raw)<aligned+20:
        return None
    base,count=struct.unpack_from(endian+"QI",raw,aligned)
    sequence=struct.unpack_from(endian+"I",raw,aligned+16)[0]
    start=aligned+20
    if count!=sequence or base!=sec*1_000_000_000+ns:
        return None
    if not count:
        return base,np.empty((0,7))
    if len(raw)<start+(count-1)*20+19:
        return None
    offsets=np.ndarray((count,),dtype=endian+"u4",buffer=raw,offset=start,strides=(20,)).astype(np.int64)
    units=np.ndarray((count,3),dtype=endian+"f4",buffer=raw,offset=start+4,strides=(20,4)).astype(float)
    tags=np.ndarray((count,),dtype="u1",buffer=raw,offset=start+17,strides=(20,))
    lines=np.ndarray((count,),dtype="u1",buffer=raw,offset=start+18,strides=(20,))
    length=np.linalg.norm(units,axis=1)
    valid=(tags==0)&(lines<4)&(offsets<=200000000)&np.isfinite(units).all(axis=1)&(abs(length-1)<1e-4)
    if not valid.all():
        return None
    stamps=base+offsets
    if cutoff is not None:
        keep=stamps<=cutoff
        if int(keep.sum())<.95*count:
            return None
        stamps=stamps[keep];units=units[keep];length=length[keep]
        count=len(stamps)
        if count==0:
            return base,np.empty((0,7))
    pos,pv=poses.interpolate(stamps)
    pan,yv=yaws.interpolate(stamps)
    if not (pv&yv).all():
        return None
    pan=pan[:,0]
    units=units/length[:,None]
    origin_c,origin_g=geometry.ray_origins(pan)
    c,g=geometry.link_coordinates(units,pan)
    direction_c=c-origin_c;direction_g=g-origin_g
    # A beam ending at the ground cannot prove absence underneath it.
    falling=direction_c[:,2]<-1e-6
    ground_distance=np.divide(.03-origin_c[:,2],direction_c[:,2],out=np.full(count,np.inf),where=falling)
    ranges=np.minimum(1.8,ground_distance)
    keep=ranges>.35
    if not keep.any():
        return base,np.empty((0,7))
    idx=np.flatnonzero(keep)
    a=origin_c[idx];b=a+direction_c[idx]*ranges[idx,None]
    a2=origin_g[idx];b2=a2+direction_g[idx]*ranges[idx,None]
    blocked=intersections(a+direction_c[idx]*.10,b,geometry.mask.layers["chassis"])
    blocked|=intersections(a2+direction_g[idx]*.10,b2,geometry.mask.layers["gimbal_yaw"])
    idx=idx[~blocked]
    if not len(idx):
        return base,np.empty((0,7))
    endpoint=rotate_z(origin_c[idx]+direction_c[idx]*ranges[idx,None],pos[idx,2])
    origin=rotate_z(origin_c[idx],pos[idx,2])
    endpoint[:,:2]+=pos[idx,:2];origin[:,:2]+=pos[idx,:2]
    rays=np.column_stack((endpoint,origin,np.full(len(idx),NO_RETURN)))
    # Retain native measured angles, deduplicate only spatially coincident rays.
    keys=np.floor(rays[:,:6]/.0125).astype(np.int32)
    first=unique_first_rows(keys)
    return base,rays[first]


def decode_cloud(msg):
    if not msg.width*msg.height:
        return np.empty((0,3))
    fields={f.name:f.offset for f in msg.fields}
    n=msg.width*msg.height
    return np.column_stack([np.ndarray((n,),dtype=">f4" if msg.is_bigendian else "<f4",
        buffer=bytes(msg.data),offset=fields[k],strides=(msg.point_step,)) for k in ("x","y","z")])

def combine_marking(rays,marks):
    # Current raw high-confidence endpoints protect already occupied voxels.
    # New far occupancy comes from the matched Point-LIO marking cloud.
    # Near returns remain immediate positive observations from the raw scan.
    rays=rays.copy()
    flags=rays[:,6].astype(int)
    far=(flags&HIT!=0)&(flags&(NEAR|WEAK_NEAR)==0)
    flags[far]=(flags[far]&~HIT)|PROTECT
    rays[:,6]=flags
    marks=marks[np.isfinite(marks).all(axis=1)]
    if len(marks):
        marks=marks[(marks[:,2]>=.06)&(marks[:,2]<=geometry.max_height)]
        if len(marks):
            origin=np.broadcast_to(rays[0,3:6],marks.shape)
            rays=np.vstack((rays,np.column_stack((marks,origin,np.full(len(marks),HIT)))))
    return rays

def cloud(stamp,rays):
    msg=PointCloud2()
    msg.header.stamp=Time(nanoseconds=int(stamp)).to_msg()
    msg.header.frame_id="odom";msg.height=1;msg.width=len(rays)
    msg.fields=[PointField(name=n,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,n in enumerate(("x","y","z","origin_x","origin_y","origin_z","flags"))]
    msg.is_bigendian=False;msg.point_step=28;msg.row_step=28*len(rays);msg.is_dense=True
    msg.data=np.ascontiguousarray(rays,dtype="<f4").tobytes()
    return msg


class EvidenceSource(Node):
    def __init__(self,paired=False):
        super().__init__("rmul_ray_evidence_source")
        self.paired=paired
        self.absence_enabled=os.environ.get("RMUL_SPHERICAL_ABSENCE")=="1"
        self.absence_by_base={}
        self.marks=deque(maxlen=8)
        yaw=mount["yaw_feedback"]
        if not mount.get("mount_confirmed") or not yaw.get("confirmed"):
            raise ValueError("measured mount and yaw calibration required")
        gap=int(yaw["max_interpolation_gap_s"]*1e9)
        self.poses=TimedHistory(gap,2)
        self.yaws=TimedHistory(gap,0)
        self.pending=deque(maxlen=8)
        self.last_base=0
        self.publisher=self.create_publisher(PointCloud2,"/rmul_demo/ray_evidence",qos_profile_sensor_data)
        self.status=self.create_publisher(String,"/rmul_demo/ray_evidence_status",10)
        self.near_pub=self.create_publisher(PointCloud2,"/rmul_demo/near_obstacles",qos_profile_sensor_data)
        self.near_status=self.create_publisher(String,"/rmul_demo/near_obstacle_status",10)
        self.create_subscription(CustomMsg,"/livox/lidar",self.on_scan,qos_profile_sensor_data,raw=True)
        if self.absence_enabled:
            self.create_subscription(CustomMsg,"/livox/no_return_directions",self.on_absence,qos_profile_sensor_data,raw=True)
        self.create_subscription(Odometry,"/rmul_demo/odometry",self.on_pose,30)
        self.create_subscription(JointState,yaw["topic"],self.on_yaw,qos_profile_sensor_data)
        if paired:
            self.create_subscription(PointCloud2,"/rmul_demo/obstacles",self.on_mark,qos_profile_sensor_data)
        self.create_timer(.02,self.drain)

    def on_mark(self,msg):
        if msg.header.frame_id=="odom":
            stamp=stamp_ns(msg.header.stamp)
            if not self.marks or stamp>self.marks[-1][0]:
                self.marks.append((stamp,decode_cloud(msg)))

    def on_pose(self,msg):
        if msg.header.frame_id=="odom" and msg.child_frame_id=="base_link":
            p=msg.pose.pose.position
            self.poses.append(stamp_ns(msg.header.stamp),[p.x,p.y,heading(msg.pose.pose.orientation)])

    def on_yaw(self,msg):
        cfg=mount["yaw_feedback"]
        if cfg["joint_name"] in msg.name:
            i=msg.name.index(cfg["joint_name"])
            if i<len(msg.position):
                angle=cfg["encoder_sign"]*(msg.position[i]-cfg["encoder_zero_rad"])
                self.yaws.append(stamp_ns(msg.header.stamp),[angle])

    def on_absence(self,raw):
        if len(raw)<12:
            return
        endian="<" if raw[1]&1 else ">"
        sec,ns=struct.unpack_from(endian+"iI",raw,4)
        base=sec*1_000_000_000+ns
        if base>0 and self.get_clock().now().nanoseconds-base<MAX_AGE+100000000:
            self.absence_by_base[base]=raw
            while len(self.absence_by_base)>8:
                self.absence_by_base.pop(min(self.absence_by_base))

    def on_scan(self,raw):
        parsed=raw_scan(raw)
        if parsed is None:
            return
        base,end,*_ = parsed
        now=self.get_clock().now().nanoseconds
        if base<=self.last_base or not -100_000_000<=now-end<=MAX_AGE:
            return
        self.last_base=base
        self.pending.append(parsed)

    def drain(self):
        now=self.get_clock().now().nanoseconds
        while self.pending:
            base,end,scan,stamps,high,near=self.pending[0]
            if now-end>MAX_AGE:
                self.pending.popleft()
                self.status.publish(String(data=json.dumps({"valid":False,"stamp_ns":end,"reason":"stale_pose"})))
                continue
            aligned=bounded_scan_cutoff(end,stamps,self.poses.latest,self.yaws.latest)
            if aligned is None:
                return
            cutoff,keep=aligned
            marks=None
            if self.paired:
                if not self.marks or self.marks[-1][0]<end-PAIR_NS:
                    return
                nearest=min(self.marks,key=lambda item:abs(item[0]-end))
                if abs(nearest[0]-end)>PAIR_NS:
                    if self.marks[-1][0]<end+PAIR_NS:
                        return
                    self.pending.popleft()
                    self.status.publish(String(data=json.dumps({"valid":False,"stamp_ns":end,"reason":"matched_mark_unavailable"})))
                    continue
                marks=nearest[1]
            self.pending.popleft()
            processing_started=time.monotonic()
            trimmed=len(stamps)-int(keep.sum())
            rays,covered=evidence(scan[keep],stamps[keep],high[keep],near[keep],self.poses,self.yaws)
            if rays is None or not len(rays):
                self.status.publish(String(data=json.dumps({"valid":False,"stamp_ns":end,"reason":"no_complete_evidence","aligned":covered})))
                continue
            near_points=rays[(rays[:,6].astype(int)&(NEAR|WEAK_NEAR))!=0,:3]
            header=Header(stamp=Time(nanoseconds=int(end)).to_msg(),frame_id="odom")
            self.near_pub.publish(point_cloud2.create_cloud_xyz32(header,near_points.astype(np.float32)))
            self.near_status.publish(String(data=json.dumps({"source_stamp_ns":end,"near_candidates":int(np.count_nonzero(near)),"aligned_points":covered,"marking_points":len(near_points)})))
            if self.paired:
                rays=combine_marking(rays,marks)
            absence_count=0
            if self.absence_enabled:
                raw=self.absence_by_base.pop(base,None)
                if raw is not None:
                    parsed=absence_rays(raw,self.poses,self.yaws,cutoff)
                    if parsed is not None and parsed[0]==base and len(parsed[1]):
                        absence_count=len(parsed[1])
                        rays=np.vstack((rays,parsed[1]))
            age=self.get_clock().now().nanoseconds-end
            if age>MAX_AGE:
                self.status.publish(String(data=json.dumps({"valid":False,"stamp_ns":end,"reason":"processing_deadline_missed"})))
                continue
            self.publisher.publish(cloud(end,rays))
            self.status.publish(String(data=json.dumps({"valid":True,"stamp_ns":end,"rays":len(rays),"near_hits":int(np.count_nonzero(rays[:,6].astype(int)&(NEAR|WEAK_NEAR))),"native_absence_rays":absence_count,"trimmed_tail_points":trimmed,"tail_cutoff_ms":(end-cutoff)/1e6,"processing_ms":(time.monotonic()-processing_started)*1000,"publish_age_ms":age/1e6})))


def offline(bag,out):
    db=sqlite3.connect(bag.resolve().as_uri()+"?mode=ro&immutable=1",uri=True)
    ids=dict(db.execute("SELECT name,id FROM topics"))
    poses,pt,pa=history(db,"odom",ids["/rmul_demo/odometry"],Odometry)
    yaws,yt,ya=history(db,"yaw",ids["/joint_states"],JointState)
    if out.exists():
        raise FileExistsError(out)
    out.parent.mkdir(parents=True,exist_ok=True)
    destination=sqlite3.connect(out)
    destination.execute("CREATE TABLE rays(arrival_ns integer,stamp_ns integer,count integer,data blob)")
    stats={"frames":0,"published":0,"rejected":0,"rays":0,"near_hits":0}
    for arrival,data in db.execute("SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",(ids["/livox/lidar"],)):
        start=time.monotonic()
        stats["frames"]+=1
        parsed=raw_scan(data)
        if parsed is None:
            stats["rejected"]+=1;continue
        base,end,scan,stamps,high,near=parsed
        if end>min(poses.latest,yaws.latest):
            stats["rejected"]+=1;continue
        rays,covered=evidence(scan,stamps,high,near,poses,yaws)
        if rays is None or not len(rays):
            stats["rejected"]+=1;continue
        ri=min(np.searchsorted(pt,end),len(pt)-1)
        rj=min(np.searchsorted(yt,end),len(yt)-1)
        causal=max(int(arrival),int(pa[ri]),int(ya[rj]))
        if causal-end>MAX_AGE:
            stats["rejected"]+=1;continue
        destination.execute("INSERT INTO rays VALUES(?,?,?,?)",(causal,end,len(rays),serialize_message(cloud(end,rays))))
        stats["published"]+=1;stats["rays"]+=len(rays)
        stats["near_hits"]+=int(np.count_nonzero(rays[:,6].astype(int)&(NEAR|WEAK_NEAR)))
        stats["max_processing_ms"]=max(stats.get("max_processing_ms",0),(time.monotonic()-start)*1000)
    destination.commit();destination.close();db.close()
    out.with_suffix(".json").write_text(json.dumps(stats,indent=2))
    print(stats,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--bag",type=Path);parser.add_argument("--out",type=Path)
    mode=parser.add_mutually_exclusive_group()
    mode.add_argument('--paired',action='store_true',default=True)
    mode.add_argument('--raw-only',action='store_true')
    args,ros_args=parser.parse_known_args()
    if args.bag:
        if args.out is None:
            parser.error("--out required with --bag")
        offline(args.bag,args.out)
    else:
        rclpy.init(args=ros_args)
        node=EvidenceSource(not args.raw_only)
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
