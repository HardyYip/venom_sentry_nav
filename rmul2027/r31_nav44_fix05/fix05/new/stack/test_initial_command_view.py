from pathlib import Path
import math
import numpy as np
import yaml
from gimbal_view import ActiveView
from near_obstacle_source import rotation_rpy
from gimbal_transform import imu_mount_at_yaw
from single_mid_view_geometry import ground_probes_visible

root=Path(__file__).resolve().parent
mount=yaml.safe_load((root/"mount.yaml").read_text())
view=ActiveView({**mount["view_control"], "gate_motion": True})
robot=np.zeros(3);base=np.eye(3)
r0=rotation_rpy(*np.radians(mount["rpy_deg"]))
t0=np.array(mount["translation_xyz_m"])
pivot=np.array(mount["yaw_feedback"]["pivot_xyz_m"])
axis=(r0@view.r_imu_scan)[:,2]
planned=math.atan2(axis[1],axis[0])
intent=planned+1.25
f=np.array([math.cos(intent),math.sin(intent)])
path=np.array([robot[:2],np.array([math.cos(planned),math.sin(planned)])])
def tick(t,pan):
    r,trans=imu_mount_at_yaw(r0,t0,pivot,pan)
    return view.tick(t,100+t,True,robot,0.,base,r,trans,pan,0.,f*.1,f*.1,f*.1)
def observe(t):
    points=np.array([[f[0]*d-f[1]*s,f[1]*d+f[0]*s,0.] for d in (.6,.8,1.1,1.5) for s in (-.04,0,.04)])
    for kind in ("raw","terrain"):view.coverage.add(kind,100+t,points)
assert not ground_probes_visible(r0@view.r_imu_scan,t0+r0@view.t_imu_scan,robot,intent)[0]
view.set_goals(["goal"]);view.set_plan(100,0,path)
for t in np.arange(0,.36,.05):
    observe(float(t));allowed,_,_=tick(float(t),0.)
    assert not allowed
assert view.initial_command_policy.target is not None
# Provide measured feedback and fresh coverage in the alternate direction.
r,t=imu_mount_at_yaw(r0,t0,pivot,1.25)
assert ground_probes_visible(r@view.r_imu_scan,t+r@view.t_imu_scan,robot,intent)[0]
dwell = view.policy.observation
req_frames = view.policy.minimum_frames
for moment in np.arange(.4, .4 + dwell - 1e-6, .05):
    observe(float(moment));allowed,_,_=tick(float(moment),1.25)
    assert not allowed
for moment in np.arange(.4 + dwell, .4 + dwell + .25, .05):
    observe(float(moment));allowed,_,_=tick(float(moment),1.25)
    if allowed:break
assert allowed and view.goal_acquired
assert view.last_diag["output_observation"]["raw_frames"]>=req_frames
assert view.last_diag["output_observation"]["surface_frames"]>=req_frames
assert view.output_permitted(intent,100+moment,robot,base,r,t)
assert not view.output_permitted(intent+math.pi,100+moment,robot,base,r,t)
print("PASS alternate initial observation, required dwell, measured final direction, opposite-direction rejection")
