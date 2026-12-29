"""Source-fresh measured coverage evaluated from the current chassis pose."""
import collections
import math
import numpy as np

class MeasuredCoverage:
    def __init__(self):
        self.frames={"raw":collections.deque(maxlen=8),"terrain":collections.deque(maxlen=8)}

    def add(self,kind,stamp,world):
        cache=self.frames[kind]
        if cache and stamp<=cache[-1][0]:
            return
        points=np.asarray(world,dtype=float)
        if points.ndim!=2 or points.shape[1]!=3:
            return
        cache.append((stamp,points[np.isfinite(points).all(axis=1)].copy()))

    def stamps(self,kind,heading,ros,not_before,robot):
        values=[]
        for stamp,points in self.frames[kind]:
            if stamp<not_before or not -.1<=ros-stamp<=.5:
                continue
            delta=points-np.asarray(robot)
            length=np.linalg.norm(delta[:,:2],axis=1)
            angles=np.arctan2(delta[:,1],delta[:,0])
            difference=np.abs(np.arctan2(np.sin(angles-heading),np.cos(angles-heading)))
            mask=(length>=.5)&(length<=3.)&(delta[:,2]>=-.15)&(delta[:,2]<=.6)&(difference+math.pi/180<=.30)
            if np.count_nonzero(mask)>=3:
                values.append(stamp)
        return values if values and ros-values[-1]<=.25 else []
