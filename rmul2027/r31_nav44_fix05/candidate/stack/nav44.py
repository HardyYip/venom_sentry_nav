"""Navigation-side Nero #44 boundary. No device access at import."""
import math
import struct
import socket
import time
import json
import os
from pathlib import Path

VEL = struct.Struct('<4sBBHIfff')
OBS = struct.Struct('<4sB3xIfQ')
TTL = 200_000_000

def wrap(a):
    if not math.isfinite(a):
        raise ValueError('nonfinite angle')
    return (a+math.pi)%math.tau-math.pi

def rotate(x,y,a):
    c,s=math.cos(a),math.sin(a)
    return x*c-y*s,x*s+y*c

def velocity(vx,vy,radar_in_base,seq):
    if not math.isfinite(vx+vy) or math.hypot(vx,vy)>.350001:
        raise ValueError('invalid or excessive planar speed')
    x,y=rotate(vx,vy,-wrap(radar_in_base))
    return VEL.pack(b'NRVC',1,3,0,seq&0xffffffff,x,y,0.)

def observation(desired,measured,stamp,seq):
    delta=wrap(desired-measured)
    if struct.unpack('<f',struct.pack('<f',delta))[0]>=math.pi:
        delta=-math.pi
    if not 0<stamp<2**64:
        raise ValueError('invalid sample time')
    return OBS.pack(b'NRGY',2,seq&0xffffffff,delta,stamp)

class Encoder:
    def __init__(self,offset):
        self.offset=wrap(offset)
        self.vseq=self.oseq=self.last_ros=self.last_ns=0

    def move(self,x,y,joint):
        data=velocity(x,y,joint+self.offset,self.vseq)
        self.vseq=(self.vseq+1)&0xffffffff
        return data

    def gaze(self,heading,joint,target,pose_ros,now_ros,now_mono):
        # Both headings refer to the same sample. The mounting offset
        # cancels in the difference, never use the drive frame's sign here.
        age=now_ros-pose_ros
        sample=now_mono-age
        if (pose_ros<=self.last_ros or not 0<=age<TTL or sample<=self.last_ns):
            return None
        packet=observation(heading+target+self.offset,heading+joint+self.offset,
                           sample,self.oseq)
        self.last_ros,self.last_ns=pose_ros,sample
        self.oseq=(self.oseq+1)&0xffffffff
        return packet

class Monitor:
    """Read-only telemetry estimate. mtime is publication, not CAN receive time."""
    def __init__(self,path):
        self.path=Path(path)
        self.last=0
        self.pid=None

    def read(self,now):
        with self.path.open('rb') as f:
            published=os.fstat(f.fileno()).st_mtime_ns
            if published<=self.last or not 0<=now-published<250_000_000:
                return None
            obj=json.load(f)
        if not all(obj.get(k) is True for k in ('running','control_enabled','ipc_running')):
            return None
        if obj.get('mock_can') is not False or not obj.get('pid'):
            return None
        if self.pid is not None and self.pid!=obj['pid']:
            raise RuntimeError('Nero restarted')
        b=obj['sentry_gimbal_feedback']['big']
        age=float(b['age_ms'])
        value=float(b['joint_angle_rad'])
        if not 0<=age<=50 or not math.isfinite(value):
            return None
        stamp=published-round(age*1e6)
        if now-stamp>=250_000_000:
            return None
        self.last=published
        self.pid=obj['pid']
        return stamp,value

class Link:
    """Single writer. Preview uses an unnamed datagram pair only."""
    def __init__(self,node,offset,path=None):
        self.n=node
        self.enc=Encoder(offset)
        self.sample=None
        self.path=path
        self.count=[0,0]
        if path:
            self.tx=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
            self.tx.setblocking(False)
        else:
            self.tx,self.rx=socket.socketpair(socket.AF_UNIX,socket.SOCK_DGRAM)

    def send(self,p):
        if self.path:
            if self.tx.sendto(p,self.path)!=24:
                raise OSError('partial datagram')
        else:
            self.tx.send(p)
            return self.rx.recv(64)

    def set_pose(self,stamp,heading,joint):
        self.sample=(round(stamp*1e9),heading,joint)

    def aim(self,target):
        if self.sample is None:return
        stamp,heading,joint=self.sample
        now=self.n.get_clock().now().nanoseconds
        p=self.enc.gaze(heading,joint,target,stamp,now,time.monotonic_ns())
        if not p:return
        data=self.send(p)
        self.count[1]+=1
        if data:
            magic,v,seq,d,ts=OBS.unpack(data)
            assert (magic,v)==(b'NRGY',2)
            return joint+d

    def publish(self,msg):
        # Also handles the stop callback and process shutdown, before any pose.
        x,y=msg.linear.x,msg.linear.y
        if msg.angular.z!=0. or not self.sample:
            x=y=0.
        joint=0.
        if self.sample:
            stamp,_,joint=self.sample
            if self.path:
                samples=self.n.yaw_history.samples
                if samples:joint=samples[-1][1]
                if not samples or not 0<=self.n.get_clock().now().nanoseconds-stamp<TTL:
                    x=y=0.
        try:
            data=self.send(self.enc.move(x,y,joint))
            self.count[0]+=1
        except (OSError,ValueError) as e:
            self.n.fault='nav44_velocity_failed: '+str(e)
            return
        if data:
            magic,v,frame,res,seq,x,y,w=VEL.unpack(data)
            assert (magic,v,frame,res,w)==(b'NRVC',1,3,0,0.)
            msg.linear.x,msg.linear.y=rotate(x,y,joint+self.enc.offset)
            self.n.preview_pub.publish(msg)

