"""Passive can1 listener for the configured sentry DM4310. Never transmits."""
import socket,struct,math,time
from collections import deque
class Axis44:
 def __init__(self,monitor):
  self.ref=monitor;self.prev=None;self.value=None;self.latest=0;self.last_ref=0
  self.pending=None;self.aligned=False;self.history=deque(maxlen=500)
  s=self.sock=socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW)
  s.setsockopt(socket.SOL_CAN_RAW,socket.CAN_RAW_FILTER,struct.pack('=II',0x24,0xc00007ff))
  s.setsockopt(socket.SOL_SOCKET,35,1)
  s.bind(('can1',));s.setblocking(False)
 def read(self,now):
  before=self.latest
  for _ in range(1024):
   try:buf,aux,flags,_=self.sock.recvmsg(16,128)
   except BlockingIOError:break
   if len(buf)!=16 or flags&(socket.MSG_TRUNC|socket.MSG_CTRUNC):raise RuntimeError('CAN truncated')
   cid,n,data=struct.unpack('=IB3x8s',buf)
   if cid!=36 or n!=8:raise RuntimeError('unexpected DM frame')
   ts=next((struct.unpack('@ll',v) for level,k,v in aux if level==socket.SOL_SOCKET and k==35),None)
   if ts is None:raise RuntimeError('missing kernel timestamp')
   t=ts[0]*1000000000+ts[1]
   if t<=self.latest or t>now:continue
   if data[0]>>4!=1:
    self.aligned=False;self.pending=None;self.history.clear();continue
   raw=25*int.from_bytes(data[1:3],'big')/65535-12.5
   if self.prev is None:self.value=raw-.129510948
   else:self.value+=math.remainder(raw-self.prev,25.)
   self.latest=t;self.prev=raw
   self.history.append((t,self.value))
  else:raise RuntimeError('CAN backlog')
  r=self.ref.read(now)
  if r:self.pending=r
  if self.pending and self.history and self.latest>=self.pending[0]:
   t,a=self.pending;self.pending=None
   u,v=min(self.history,key=lambda p:abs(p[0]-t))
   if abs(u-t)<=5000000:
    if not self.aligned:
     self.value+=round((a-v)/25.)*25.
     self.history.clear();self.aligned=True
     v+=round((a-v)/25.)*25.
    if abs(math.remainder(a-v,math.tau))>.02:raise RuntimeError('CAN joint mismatch')
    self.last_ref=t
  if self.aligned and self.latest>before and 0<=now-self.last_ref<250000000 and 0<=now-self.latest<50000000:
   return self.latest,self.value
if __name__=='__main__':
 import sys
 from nav44 import Monitor
 x=Axis44(Monitor(sys.argv[1]));end=time.monotonic()+25;out=[]
 while time.monotonic()<end:
  t=time.time_ns()
  try:r=x.read(t)
  except (OSError,TypeError,ValueError):r=None
  if r:out.append((r[0],r[1],(t-r[0])/1e6))
  time.sleep(.02)
 print('accepted',len(out),'max_age_ms',max(z for _,_,z in out),'max_gap_ms',max((b[0]-a[0])/1e6 for a,b in zip(out,out[1:])))

