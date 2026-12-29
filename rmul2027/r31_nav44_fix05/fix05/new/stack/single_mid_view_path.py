"""Planned gaze only: radial lookahead ignores short loops near the robot."""
import math
import numpy as np

def path_heading(points,robot,distance=.8):
    points=np.asarray(points,dtype=float);robot=np.asarray(robot,dtype=float)
    if points.ndim!=2 or points.shape[1]!=2 or len(points)==0 or robot.shape!=(2,) or not np.isfinite(points).all() or not np.isfinite(robot).all():return None
    if not math.isfinite(distance) or distance<=0:raise ValueError('invalid gaze lookahead')
    closest=int(np.argmin(np.linalg.norm(points-robot,axis=1)));following=points[closest:]
    far=np.flatnonzero(np.linalg.norm(following-robot,axis=1)>=distance)
    delta=(following[far[0]] if len(far) else following[-1])-robot
    return math.atan2(delta[1],delta[0]) if np.linalg.norm(delta)>.05 else None
