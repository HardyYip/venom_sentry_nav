"""Navigation-side Nero #44 boundary. No device access at import."""
import math
import struct
import socket
import time
import json
import os
import tempfile
from pathlib import Path

VEL = struct.Struct('<4sBBHIfff')
OBS = struct.Struct('<4sB3xIfQ')
FB = struct.Struct('<4sBBBBIfQd')
FB_SUB = b'NRFB\x01\x00\x00\x00'
FB_VALID = 0x01
FB_RUNNABLE = 0x02
FRAME_CHASSIS = 1
FRAME_RADAR = 3
TTL = 200_000_000


def wrap(a):
    if not math.isfinite(a):
        raise ValueError('nonfinite angle')
    return (a+math.pi)%math.tau-math.pi


def rotate(x,y,a):
    c,s=math.cos(a),math.sin(a)
    return x*c-y*s,x*s+y*c


def velocity(vx,vy,frame_in_base,seq,frame=FRAME_CHASSIS):
    if not math.isfinite(vx+vy) or math.hypot(vx,vy)>.550001:
        raise ValueError('invalid or excessive planar speed')
    if frame not in (FRAME_CHASSIS, FRAME_RADAR):
        raise ValueError('unsupported velocity frame')
    x,y=rotate(vx,vy,-wrap(frame_in_base))
    return VEL.pack(b'NRVC',1,frame,0,seq&0xffffffff,x,y,0.)


def observation(desired,measured,stamp,seq):
    delta=wrap(desired-measured)
    if struct.unpack('<f',struct.pack('<f',delta))[0]>=math.pi:
        delta=-math.pi
    if not 0<stamp<2**64:
        raise ValueError('invalid sample time')
    return OBS.pack(b'NRGY',2,seq&0xffffffff,delta,stamp)


def parse_feedback(buf):
    if len(buf)!=FB.size:
        return None
    magic,ver,flags,drv_status,reserved,seq,vel,rx_ns,angle=FB.unpack(buf)
    if magic!=b'NRFB' or ver!=1 or reserved!=0:
        return None
    if (flags&~(FB_VALID|FB_RUNNABLE))!=0:
        return None
    if not (math.isfinite(angle) and math.isfinite(vel)):
        return None
    return {
        'seq': seq,
        'rx_realtime_ns': rx_ns,
        'joint_angle_rad': angle,
        'joint_velocity_rad_s': vel,
        'driver_status': drv_status,
        'valid': bool(flags&FB_VALID),
        'runnable': bool(flags&FB_RUNNABLE),
    }


class Encoder:
    def __init__(self,offset,chassis_yaw_in_base=0.0,velocity_frame=FRAME_CHASSIS):
        self.offset=wrap(offset)
        self.chassis_yaw_in_base=wrap(chassis_yaw_in_base)
        if velocity_frame not in (FRAME_CHASSIS, FRAME_RADAR):
            raise ValueError('unsupported velocity frame')
        self.velocity_frame=velocity_frame
        self.vseq=self.oseq=self.last_ros=self.last_ns=0

    def move(self,x,y,joint=0.):
        if self.velocity_frame==FRAME_CHASSIS:
            data=velocity(x,y,self.chassis_yaw_in_base,self.vseq,FRAME_CHASSIS)
        else:
            data=velocity(x,y,joint+self.offset,self.vseq,FRAME_RADAR)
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

    def check_health(self,now):
        with self.path.open('rb') as f:
            published=os.fstat(f.fileno()).st_mtime_ns
            if not -50_000_000<=now-published<500_000_000:
                return False
            obj=json.load(f)
        if not all(obj.get(k) is True for k in ('running','control_enabled','ipc_running')):
            return False
        if obj.get('mock_can') is not False or not obj.get('pid'):
            return False
        if self.pid is not None and self.pid!=obj['pid']:
            raise RuntimeError('Nero restarted')
        self.last=published
        self.pid=obj['pid']
        return True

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
    """Single writer + optional NRFB v1 telemetry receiver on the same UDS socket."""
    def __init__(self,node,offset,path=None,chassis_yaw_in_base=0.0,
                 velocity_frame=FRAME_CHASSIS,feedback=False):
        self.n=node
        self.enc=Encoder(offset,chassis_yaw_in_base,velocity_frame)
        self.sample=None
        self.path=path
        self.client_dir=None
        self.count=[0,0]
        self.last_fb_stamp=0
        self.last_sub_mono=-math.inf
        if path:
            self.tx=socket.socket(socket.AF_UNIX,socket.SOCK_DGRAM)
            if feedback:
                # Bind only for explicit NRFB subscribers. Never unlink another client.
                self.client_dir = tempfile.TemporaryDirectory(prefix='nrfb-', dir='/tmp')
                try:
                    self.tx.bind(str(Path(self.client_dir.name) / 'rx'))
                except OSError:
                    self.close()
                    raise
            self.tx.setblocking(False)
        else:
            self.tx,self.rx=socket.socketpair(socket.AF_UNIX,socket.SOCK_DGRAM)

    def close(self):
        self.tx.close()
        if not self.path:
            self.rx.close()
        if self.client_dir is not None:
            self.client_dir.cleanup()
            self.client_dir = None

    def send(self,p):
        if self.path:
            if self.tx.sendto(p,self.path)!=len(p):
                raise OSError('partial datagram')
        else:
            self.tx.send(p)
            return self.rx.recv(64)

    def subscribe_feedback(self,force=False):
        if self.client_dir is None:
            return
        now=time.monotonic()
        if not force and now-self.last_sub_mono<0.5:
            return
        try:
            self.tx.sendto(FB_SUB,self.path)
            self.last_sub_mono=now
        except OSError:
            pass

    def drain_feedback(self,now_ns):
        if self.client_dir is None:
            return []
        self.subscribe_feedback()
        out=[]
        for _ in range(256):
            try:
                buf=self.tx.recv(64)
            except BlockingIOError:
                break
            parsed=parse_feedback(buf)
            if not parsed or not parsed['valid']:
                continue
            stamp=parsed['rx_realtime_ns']
            if stamp<=self.last_fb_stamp:
                continue
            if not stamp or not -50_000_000<=now_ns-stamp<250_000_000:
                continue
            self.last_fb_stamp=stamp
            out.append((stamp,parsed['joint_angle_rad'],parsed['joint_velocity_rad_s'],parsed['runnable']))
        return out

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
            assert (magic,v,frame,res,w)==(b'NRVC',1,self.enc.velocity_frame,0,0.)
            back=self.enc.chassis_yaw_in_base if frame==FRAME_CHASSIS else joint+self.enc.offset
            msg.linear.x,msg.linear.y=rotate(x,y,back)
            self.n.preview_pub.publish(msg)
