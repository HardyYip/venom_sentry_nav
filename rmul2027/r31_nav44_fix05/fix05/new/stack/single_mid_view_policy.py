"""Bounded, fail-closed single-MID observation policy; no ROS or truth inputs."""
import math

def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))

class ViewPolicy:
    def __init__(self,timeout=8.,observation=.4,max_age=.25,frames=3):
        limits = [observation, max_age] if timeout is None else [timeout, observation, max_age]
        if any(not math.isfinite(x) or x <= 0 for x in limits) or frames < 1:
            raise ValueError('invalid view limits')
        self.timeout=timeout;self.observation=observation;self.max_age=max_age;self.minimum_frames=frames
        self.target=None;self.started=None;self.observing=None;self.observation_ros=None;self.state='idle';self.raw=[];self.terrain=[]
    def reset(self):self.target=None;self.started=None;self.observing=None;self.observation_ros=None;self.state='idle';self.raw=[];self.terrain=[]
    def heading(self,target,wall,force=False):
        if not all(math.isfinite(x) for x in [target,wall]):self.state='failed';return
        if self.state=='failed':return
        if force or self.target is None or abs(wrap(target-self.target))>.20:
            if self.started is None or self.state=='ready':self.started=wall
            self.target=target;self.observing=None;self.observation_ros=None;self.raw=[];self.terrain=[];self.state='aiming'
    def observe(self,kind,stamp,ros,eligible):
        if self.state not in ['observing','ready'] or not eligible or self.observation_ros is None:return
        if not all(math.isfinite(x) for x in [stamp,ros]) or stamp<self.observation_ros or not -.1<=ros-stamp<=self.max_age:return
        values=self.raw if kind=='raw' else self.terrain
        if not values or stamp>values[-1]:values.append(stamp);del values[:-8]
    def step(self,wall,ros,aligned,healthy,active):
        if not all(math.isfinite(x) for x in [wall,ros]):self.state='failed'
        if self.state=='failed':return False,self.state
        if self.target is None:return False,'idle'
        if (self.timeout is not None and self.started is not None and self.state != 'ready'
                and wall - self.started >= self.timeout):
            self.state = 'failed'
            return False, 'observation_timeout'
        if not healthy:
            self.observing=None;self.raw=[];self.terrain=[];self.state='aiming';return False,'waiting_fresh_inputs'
        if not aligned:
            self.observing=None;self.raw=[];self.terrain=[];self.state='aiming';return False,'aiming'
        if self.observing is None:
            self.observing=wall;self.observation_ros=ros;self.state='observing';self.raw=[];self.terrain=[]
        fresh=lambda a:len(a)>=self.minimum_frames and -.1<=ros-a[-1]<=self.max_age
        if wall-self.observing>=self.observation and fresh(self.raw) and fresh(self.terrain):self.state='ready';return bool(active),'ready'
        if self.state=='ready':
            self.state='observing';self.started=wall;self.observing=wall;self.observation_ros=ros;self.raw=[];self.terrain=[]
        return False,'observing'


class StableHeading:
    """Steering selection only; never authorizes a velocity request."""
    def __init__(self,seconds=.30,tolerance=.20):
        if seconds<=0 or tolerance<=0 or not all(math.isfinite(v) for v in [seconds,tolerance]):raise ValueError('invalid steering limits')
        self.seconds=seconds;self.tolerance=tolerance;self.reset()
    def reset(self):self.target=None;self.started=None
    def update(self,target,wall):
        if target is None or not all(math.isfinite(v) for v in [target,wall]):self.reset();return False
        if self.target is None or abs(wrap(target-self.target))>self.tolerance or wall<self.started:
            self.target=target;self.started=wall
        return wall-self.started>=self.seconds
