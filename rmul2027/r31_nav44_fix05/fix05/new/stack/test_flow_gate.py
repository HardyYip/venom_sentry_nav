from pathlib import Path
import math,yaml,numpy as np
from gimbal_view import ActiveView,limited_planar_command,direction
from single_mid_view_geometry import ground_probes_visible
from near_obstacle_source import rotation_rpy
from geometry_filter import inside_cylinder
cfg=yaml.safe_load((Path(__file__).resolve().parent/"mount.yaml").read_text())
# Self returns cannot contribute to motion coverage. Keep the space above
# the CAD envelope and the gap between the shell and planning radius visible.
points = np.array([[.25, 0., .46], [0., .29, .41], [.25, 0., .657]])
assert inside_cylinder(points, cfg['self_cylinder']).tolist() == [True, False, False]
v=ActiveView({**cfg["view_control"], "gate_motion": True})
robot=np.zeros(3);base=np.eye(3)
rotation=rotation_rpy(*np.radians(cfg["rpy_deg"]))
translation=np.array(cfg["translation_xyz_m"])
scan_r=base@rotation@v.r_imu_scan
scan_o=robot+base@(translation+rotation@v.t_imu_scan)
axis=scan_r[:,2]
look=math.atan2(axis[1],axis[0])
visible,fov=ground_probes_visible(scan_r,scan_o,robot,look)
assert visible,(look,fov)
forward=np.array([math.cos(look),math.sin(look)])
opposite=-forward
def add(stamp):
    points=np.array([[r*forward[0]-side*forward[1],r*forward[1]+side*forward[0],0.] for r in (.6,.8,1.1,1.5) for side in (-.04,0.,.04)])
    v.observe_odom(stamp,points)
def tick(t,raw=forward,smooth=forward,out=forward,healthy=True):
    return v.tick(t,100+t,healthy,robot,0.,base,rotation,translation,0.,0.,raw,smooth,out)
v.set_goals(["goal"])
a,reason,_=tick(0.,out=forward*.02)
assert not a and reason=="observing",(a,reason)
for i in range(1,11):
    add(100+i*.05)
    a,reason,_=tick(i*.05)
assert a and v.goal_acquired
# Prior raw output can be unseen, but this exact, actually sent vector is observed.
add(100.55)
assert tick(.55,raw=opposite,smooth=forward,out=forward*.02)[0]
assert v.output_permitted(look,100.55,robot,base,rotation,translation)
# Tiny actual output is still direction checked, even if raw/smooth are good.
add(100.60)
assert not tick(.60,raw=forward,smooth=forward,out=opposite*.005)[0]
assert not v.output_permitted(look+math.pi,100.60,robot,base,rotation,translation)
# With a true ramp-limited turn, the actual direction can remain in the observed view.
ramped=limited_planar_command(-forward*.35,forward*.1,.05,.35,.35)
assert np.dot(ramped,forward)>0
assert np.linalg.norm(ramped-forward*.1)<=.35*.05+1e-9
add(100.65)
assert tick(.65,raw=opposite,smooth=opposite,out=ramped)[0]
# Loss of health cannot preserve authorization; reacquisition is mandatory.
assert not tick(.70,healthy=False)[0]
assert not v.goal_acquired
assert not v.output_permitted(look,100.70,robot,base,rotation,translation)
add(100.75)
assert not tick(.75)[0]
for i in range(16,26):
    add(100+i*.05)
    a,reason,_=tick(i*.05)
assert a
# Observations without the required freshness cannot authorize a command.
assert not tick(1.70)[0]
v.set_goals(["a","b"])
assert tick(1.75)[1]=="multiple_goals"
v.set_goals([])
assert tick(1.80)[1]=="idle"
# Decoupled lookahead mode (gate_motion=False): smoothly tracks upcoming path
# turns with deadband, never blocks healthy motion, still fails closed on unhealthy/idle.
d = ActiveView({**cfg["view_control"], "gate_motion": False})
d.set_goals(["goal"])
right = np.array([forward[1], -forward[0]])
turn_pts = np.array([forward * r for r in np.linspace(0., .9, 10)] +
                    [forward * .9 + right * r for r in np.linspace(.1, 1.5, 15)])
d.set_plan(100., 0., turn_pts)
ok, rsn, cmd = d.tick(0., 100., True, robot, 0., base, rotation, translation, 0., 0., opposite*.2, opposite*.2, opposite*.2)
assert ok and rsn == "ready" and cmd is not None
assert d.output_permitted(look + math.pi, 100., robot, base, rotation, translation)
# Tiny heading noise within deadband must not move gaze target.
first_target = d.policy.target
d.set_plan(100.05, .05, np.array([robot[:2], np.array([math.cos(first_target + .03), math.sin(first_target + .03)]) * 2.]))
d.tick(.05, 100.05, True, robot, 0., base, rotation, translation, 0., 0., forward*.2, forward*.2, forward*.2)
assert d.policy.target == first_target
assert not d.tick(.10, 100.10, False, robot, 0., base, rotation, translation, 0., 0., forward*.2, forward*.2, forward*.2)[0]
d.set_goals([])
assert d.tick(.15, 100.15, True, robot, 0., base, rotation, translation, 0., 0., forward*.2, forward*.2, forward*.2)[1] == "idle"
print("PASS initial acquisition, observed final direction, unobserved tiny speed, safe ramp, health reset, reacquisition, stale evidence, multiple goals, idle, decoupled lookahead")

