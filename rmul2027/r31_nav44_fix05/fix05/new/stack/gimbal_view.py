"""Active large-yaw observation adapted from the qualified single-MID policy.

The caller supplies measured, source-aligned poses and points. This class never
publishes a chassis or gimbal command directly.
"""
import math
import numpy as np

from single_mid_view_policy import ViewPolicy, StableHeading, wrap
from single_mid_view_path import path_heading
from single_mid_view_geometry import ground_probes_visible
from single_mid_view_coverage import MeasuredCoverage
from geometry_filter import unique_first_rows


def direction(vector, heading, minimum=.01):
    vector=np.asarray(vector,dtype=float)
    if vector.shape!=(2,) or not np.isfinite(vector).all() or not math.isfinite(heading):
        return None
    return wrap(heading + math.atan2(vector[1], vector[0])) if np.linalg.norm(vector)>minimum else None


def limited_planar_command(command, previous, elapsed, speed_cap, accel_cap):
    """Exact adapter planar ramp used both before and after the view gate."""
    vector=np.asarray(command,dtype=float).copy()
    if vector.shape!=(2,) or not np.isfinite(vector).all():
        return np.zeros(2)
    norm=np.linalg.norm(vector)
    if norm>speed_cap:
        vector*=speed_cap/norm
    delta=vector-np.asarray(previous,dtype=float)
    change=np.linalg.norm(delta)
    allowed=accel_cap*min(max(elapsed,0.),.1)
    if change>allowed:
        vector=np.asarray(previous,dtype=float)+delta*(allowed/change)
    return vector


class ActiveView:
    def __init__(self, config):
        obs_s = float(config.get('observation_s', .4))
        min_frames = int(config.get('minimum_frames', 3))
        stable_s = float(config.get('stable_heading_s', .30))
        self.policy = ViewPolicy(timeout=config.get('observation_timeout_s', 8.),
                                 observation=obs_s, frames=min_frames)
        self.steering = StableHeading(seconds=stable_s)
        self.intent_steering = StableHeading(seconds=stable_s)
        self.initial_command_policy = ViewPolicy(timeout=config.get('observation_timeout_s', 8.),
                                                 observation=obs_s, frames=min_frames)
        self.coverage = MeasuredCoverage()
        self.align_gyro = float(config.get('align_gyro_rad_s', .08))
        if not math.isfinite(self.align_gyro) or not 0 < self.align_gyro <= 1.0:
            raise ValueError('align_gyro_rad_s must be in (0, 1.0]')
        self.turn_lookahead = float(config.get('turn_lookahead_m', 1.35))
        if not math.isfinite(self.turn_lookahead) or not .4 <= self.turn_lookahead <= 3.0:
            raise ValueError('turn_lookahead_m must be in [0.4, 3.0]')
        self.gate_motion = bool(config.get('gate_motion', True))
        self.gaze_deadband = float(config.get('gaze_deadband_rad', .10))
        if not math.isfinite(self.gaze_deadband) or not 0 <= self.gaze_deadband <= .5:
            raise ValueError('gaze_deadband_rad must be in [0, 0.5]')
        self.t_imu_scan = np.array(config['imu_from_scan_translation_m'], dtype=float)
        self.r_imu_scan = np.array(config['imu_from_scan_rotation'], dtype=float).reshape(3,3)
        if (self.t_imu_scan.shape != (3,) or not np.isfinite(self.t_imu_scan).all() or
            not np.allclose(self.r_imu_scan.T @ self.r_imu_scan,np.eye(3),atol=1e-6) or
            not math.isclose(np.linalg.det(self.r_imu_scan),1.,abs_tol=1e-6)):
            raise ValueError('invalid calibrated IMU-to-scan transform')
        self.slew = float(config.get('slew_rad_s', .8))
        if not 0 < self.slew <= 3.5:
            raise ValueError('gimbal slew must be greater than zero and at most 3.5 rad per second')
        self.active_id = None
        self.multiple_goals = False
        self.recheck_until=-1.
        self.central=None
        self.flank_until=-1.
        self.trailing_until=-1.
        self.flank=None
        self.tracks=[]
        self.plan = None
        self.target_command = None
        self.last_tick = None
        self.last_diag = {}
        self.goal_acquired=False
        self.goal_barrier=None

    def set_goals(self, goals):
        new = goals[0] if len(goals) == 1 else None
        if new != self.active_id or len(goals) != 1:
            self.flank=None
            self.central=None
            self.recheck_until=self.flank_until=self.trailing_until=-1.
            self.policy.reset()
            self.steering.reset()
            self.intent_steering.reset()
            self.initial_command_policy.reset()
            self.target_command = None
            self.plan = None
            self.goal_acquired=False
            self.goal_barrier=None
        self.active_id = new
        self.multiple_goals = len(goals) > 1

    def set_plan(self, stamp, wall, points):
        if len(points) and np.isfinite(points).all():
            self.plan = (stamp,wall,points)

    def observe_odom(self, stamp, points):
        if not self.active_id:
            return
        # MeasuredCoverage evaluates range and bearing against the current
        # chassis pose. Keep the independent horizontal-cell support check.
        self.coverage.add('raw', stamp, points)
        flank = (points[:,2] > .10) & (points[:,2] < .65)
        self.flank = (stamp, points[flank,:2])
        support = points[(points[:,2] >= -.15) & (points[:,2] <= .6)]
        if len(support):
            cells = np.floor(support[:,:2] / .025).astype(np.int64)
            self.coverage.add('terrain', stamp, support[unique_first_rows(cells)])

    def observation(self, heading, ros, scan_rotation, scan_origin, robot, barrier=None):
        if heading is None:
            return {'permit':False,'fov_ok':False,'fov_deg':[],'raw_frames':0,'surface_frames':0}
        visible,fov=ground_probes_visible(scan_rotation,scan_origin,robot,heading)
        if barrier is None:
            barrier=self.goal_barrier if self.goal_acquired else self.policy.observation_ros
        counts=[
            len(self.coverage.stamps(kind,heading,ros,barrier,robot)) if barrier is not None else 0
            for kind in ('raw','terrain')
        ]
        return {'permit':visible and min(counts)>=self.policy.minimum_frames,'fov_ok':visible,'fov_deg':fov,
                'raw_frames':counts[0],'surface_frames':counts[1]}

    def tick(self,wall,ros,healthy,robot,heading,base_rotation,rotation,translation,
             current_yaw,imu_gyro,raw_vector,smoothed_vector,output_vector=None):
        dt=.05 if self.last_tick is None else min(.1,max(.001,wall-self.last_tick))
        self.last_tick=wall
        if not self.active_id or self.multiple_goals:
            self.last_diag={'permit':False,'reason':'idle' if not self.multiple_goals else 'multiple_goals'}
            return False,self.last_diag['reason'],None
        if not healthy:
            # Lose authorization when pose, LiDAR, IMU or feedback is stale.
            # A healthy return must complete the initial observation again.
            self.flank=None
            self.central=None
            self.recheck_until=self.flank_until=self.trailing_until=-1.
            self.policy.reset()
            self.steering.reset()
            self.intent_steering.reset()
            self.initial_command_policy.reset()
            self.goal_acquired=False
            self.goal_barrier=None
            self.target_command=None
            self.last_diag={'permit':False,'reason':'waiting_fresh_inputs'}
            return False,'waiting_fresh_inputs',None
        scan_rotation=base_rotation@rotation@self.r_imu_scan
        scan_origin=robot+base_rotation@(translation+rotation@self.t_imu_scan)
        axis=scan_rotation[:,2]
        aperture=math.atan2(axis[1],axis[0])
        raw=direction(raw_vector,heading)
        smooth=direction(smoothed_vector,heading)
        actual=direction(smoothed_vector if output_vector is None else output_vector,heading,1e-6)
        planned=None
        turn_planned=None
        if self.plan is not None:
            stamp,received,points=self.plan
            if -.1<=ros-stamp<=1. and wall-received<=1.:
                planned=path_heading(points,robot[:2])
                turn_planned=path_heading(points,robot[:2],distance=self.turn_lookahead)
        if not self.gate_motion:
            # Decoupled active lookahead mode: smoothly aim the big-yaw along the
            # upcoming global path (with deadband to prevent jitter) without
            # blocking chassis velocity. Collision safety stays in EvidenceLayer
            # and InflationAwareController.
            look=turn_planned if turn_planned is not None else (
                planned if planned is not None else (smooth if smooth is not None else raw))
            source=('path' if turn_planned is not None or planned is not None
                    else ('smoothed' if smooth is not None else 'controller'))
            command=None
            gaze=None
            if look is not None:
                if self.policy.target is None or abs(wrap(look-self.policy.target))>self.gaze_deadband:
                    self.policy.target=look
                gaze=self.policy.target
                target=current_yaw+wrap(gaze-aperture)
                if self.target_command is None:
                    self.target_command=current_yaw
                self.target_command+=float(np.clip(target-self.target_command,-self.slew*dt,self.slew*dt))
                command=self.target_command
            self.goal_acquired=True
            visible,fov=(ground_probes_visible(scan_rotation,scan_origin,robot,gaze)
                         if gaze is not None else (False,[]))
            self.last_diag={'permit':True,'reason':'ready','policy':'lookahead',
                            'gate_motion':False,'goal_acquired':True,
                            'gimbal_feedback_rad':current_yaw,'gimbal_target_rad':command,
                            'aperture_rad':aperture,'look_rad':look,
                            'initial_alternate_target_rad':None,'gaze_rad':gaze,
                            'look_source':source,'requested_rad':raw,'smoothed_rad':smooth,
                            'output_rad':actual if actual is not None else look,
                            'error_rad':wrap(gaze-aperture) if gaze is not None else None,
                            'fov_deg':fov,'fov_ok':visible,'imu_gyro_rad_s':imu_gyro,
                            'raw_frames':0,'surface_frames':0,
                            'output_observation':{'permit':True,'fov_ok':visible,'fov_deg':fov,
                                                  'raw_frames':0,'surface_frames':0}}
            return True,'ready',command
        # Remember a compact return across the route. Recheck only after
        # its lateral displacement, not for every wall along the route.
        if planned is not None and self.flank is not None and 0<=ros-self.flank[0]<.25:
            goal=self.plan[2][-1]-robot[:2]
            along=goal/max(1e-6,np.linalg.norm(goal))
            rel=self.flank[1]-robot[:2]
            x=rel@along
            y=rel@np.array([-along[1],along[0]])
            select=(x>.75)&(x<2.5)&(np.abs(y)<.95)
            if np.count_nonzero(select)>=5 and np.ptp(y[select])<.85 and np.ptp(x[select])<.85:
                mid=float(np.median(y[select]))
                center=np.median(self.flank[1][select],axis=0)
                if abs(mid)<.18:
                    self.central=(self.flank[0],center)
                elif self.central and .10<=self.flank[0]-self.central[0]<1.5:
                    diff=center-self.central[1]
                    if abs(mid)>.24 and abs(diff@along)<.35 and np.sign(mid)*(along[0]*diff[1]-along[1]*diff[0])>.12:
                        self.recheck_until=ros+.95
                        # Keep the low front edge sampled until a passage opens.
                        self.recheck_bias=-math.copysign(.58,mid) if np.min(abs(y[select]))>.21 else 0.
        # Aim using the persistent smoothed intent. The raw controller vector
        # is useful for initial gaze, but it is never an additional veto on
        # a different, observed, acceleration-limited command.
        intent=direction(smoothed_vector,heading,.02)
        intent_stable=self.intent_steering.update(intent,wall)
        alternate=self.initial_command_policy
        # While still acquiring the first view, the collision-checked
        # controller may need a tangent that differs from global lookahead.
        # Aim a stable contrary command while keeping the original path
        # acquisition as an independent, fully checked alternative.
        if not self.goal_acquired and intent_stable:
            contrary=(planned is not None and abs(wrap(intent-planned))>.20)
            visible,_=ground_probes_visible(
                scan_rotation,scan_origin,robot,actual if actual is not None else intent)
            compact_start=(self.central is not None and 0<=ros-self.central[0]<1.
                           and planned is not None and abs(wrap(intent-planned))<.20)
            if alternate.target is not None or (contrary and not visible) or compact_start:
                alternate.heading(intent,wall)
        if planned is not None and not self.goal_acquired:
            look,source=planned,'path'
        elif intent is not None:
            look,source=intent,'smoothed'
        elif planned is not None:
            look,source=planned,'path'
        else:
            look,source=raw,'controller'
        authorized=actual if actual is not None else (smooth if smooth is not None else look)
        if look is None or authorized is None:
            self.last_diag={'permit':False,'reason':'waiting_for_direction'}
            return False,'waiting_for_direction',None

        stable=self.steering.update(look,wall)
        if self.policy.target is None:
            self.policy.heading(planned if planned is not None else look,wall)
        measured=self.observation(authorized,ros,scan_rotation,scan_origin,robot)
        if self.goal_acquired and measured['permit']:
            # Preserve a valid observed direction through gaze retargeting.
            # Only a stable intent that is itself currently measured may move
            # the gaze target without starting a new observation cycle.
            if stable and abs(wrap(look-self.policy.target))>.20:
                if self.observation(look,ros,scan_rotation,scan_origin,robot)['permit']:
                    self.policy.target=look
            permit,reason=True,'ready'
        else:
            # If motion is held, aim the real smoothed direction only after
            # it is stable. During initial acquisition the planned lookahead
            # is held until a persistent contrary command actually needs view.
            if stable and abs(wrap(look-self.policy.target))>.20:
                if not measured['permit']:
                    self.policy.heading(look,wall,force=True)
            error=wrap(self.policy.target-aperture)
            visible,_=ground_probes_visible(scan_rotation,scan_origin,robot,self.policy.target)
            aligned=visible and (self.policy.state=='ready' or (abs(error)<=math.radians(15.) and imu_gyro<=self.align_gyro))
            barrier=self.policy.observation_ros
            if barrier is not None:
                self.policy.raw=self.coverage.stamps('raw',self.policy.target,ros,barrier,robot)
                self.policy.terrain=self.coverage.stamps('terrain',self.policy.target,ros,barrier,robot)
            ready,reason=self.policy.step(wall,ros,aligned,True,True)
            if not ready and not self.goal_acquired and alternate.target is not None:
                alternate_visible,_=ground_probes_visible(
                    scan_rotation,scan_origin,robot,alternate.target)
                alternate_error=wrap(alternate.target-aperture)
                alternate_aligned=(alternate_visible and
                    (alternate.state=='ready' or
                     (abs(alternate_error)<=math.radians(15.) and imu_gyro<=self.align_gyro)))
                if alternate.observation_ros is not None:
                    alternate.raw=self.coverage.stamps(
                        'raw',alternate.target,ros,alternate.observation_ros,robot)
                    alternate.terrain=self.coverage.stamps(
                        'terrain',alternate.target,ros,alternate.observation_ros,robot)
                alternate_ready,alternate_reason=alternate.step(
                    wall,ros,alternate_aligned,True,True)
                if alternate_ready:
                    self.policy,self.initial_command_policy=alternate,self.policy
                    ready,reason=alternate_ready,alternate_reason
            if ready and not self.goal_acquired:
                self.goal_acquired=True
                self.goal_barrier=self.policy.observation_ros
            measured=self.observation(authorized,ros,scan_rotation,scan_origin,robot)
            permit=self.goal_acquired and self.policy.state!='failed' and measured['permit']
            if permit:
                reason='ready'
            elif self.goal_acquired and self.policy.state=='ready':
                reason='output_direction_not_observed'

        command=None
        if self.policy.state=='failed':
            permit=False
            reason='observation_timeout'
        else:
            gaze=self.policy.target
            if not self.goal_acquired and alternate.target is not None and alternate.state!='failed':
                gaze=alternate.target
            # Once acquired, keep the horizontal horizon inside the tilted
            # scan, and lead turns without granting any additional permission.
            if not self.goal_acquired:
                # Hold within the existing 15 degree alignment tolerance.
                err=wrap(gaze-aperture)
                if self.central is not None and 0<=ros-self.central[0]<1. and planned is not None:
                    delta=self.plan[2][-1]-robot[:2]
                    aim=math.atan2(delta[1],delta[0])
                    gaze=wrap(gaze+float(np.clip(wrap(aim-gaze),-.22,.22)))
                else:
                    gaze=wrap(gaze-float(np.clip(err,-.20,.20)))
            if self.goal_acquired and actual is not None:
                lead=wrap(raw-actual) if raw is not None else 0.
                turn_delta=wrap(turn_planned-actual) if turn_planned is not None else 0.
                # Pre-aim into upcoming turns along the global path while keeping
                # the active motion direction inside the +/-30 deg ground FOV.
                if turn_planned is not None and abs(turn_delta)>.18:
                    bias=float(np.clip(turn_delta*1.2,-.52,.52))
                else:
                    bias=0.
                if planned is not None:
                    goal=self.plan[2][-1]-robot[:2]
                    bearing=math.atan2(goal[1],goal[0])
                    if abs(turn_delta)<=.12 and abs(wrap(bearing-actual))>.60:
                        bias=float(np.clip(wrap(bearing-actual),-.48,.48))
                    if self.flank is not None and 0<=ros-self.flank[0]<.25 and abs(wrap(bearing-actual))<.60 and abs(turn_delta)<=.20:
                        front=np.array([math.cos(bearing),math.sin(bearing)])
                        rel=self.flank[1]-robot[:2]
                        f=rel@front
                        y=rel@np.array([-front[1],front[0]])
                        side=y[(f>.75)&(f<2.5)&(np.abs(y)<2.)]
                        if len(side)>=5 and np.min(np.abs(side))>.7:
                            bias=math.copysign(.5,float(np.median(side)))
                            # Reserve time to turn only for compact clusters
                            # close to the route. Distant passing objects
                            # still guide gaze but do not cap forward speed.
                            if (np.ptp(side)<.85 and abs(float(np.median(side)))<1.60
                                    and not self.tracks):
                                self.flank_until=wall+.35
                if ros < self.recheck_until and planned is not None and abs(wrap(bearing-actual))<.60:
                    bias=float(np.clip(wrap(bearing+self.recheck_bias-actual),-.50,.50))
                if abs(lead)>.15 and abs(turn_delta)<=.25:
                    bias=float(np.clip(lead,-.52,.52))
                gaze=wrap(actual+bias) if permit else actual
            # On a crossing, inspect the trailing side instead of chasing
            # short lived reverse commands while waiting for a clear path.
            if self.goal_acquired and planned is not None:
                goal=self.plan[2][-1]-robot[:2]
                bearing=math.atan2(goal[1],goal[0])
                for stamp,x,y,vx,vy in self.tracks:
                    speed=math.hypot(vx,vy)
                    if not (0<=ros-stamp<=.4 and .15<speed<3.5): continue
                    dx,dy=x-robot[0],y-robot[1]
                    eta=-(dx*vx+dy*vy)/speed**2
                    if not (-.3<eta<3.5 and math.hypot(dx,dy)<2.2):continue
                    if abs(math.cos(math.atan2(vy,vx)-bearing))>.4:continue
                    if dx*math.cos(bearing)+dy*math.sin(bearing)<.4:continue
                    trailing=math.atan2(.8*math.sin(bearing)-vy/speed,.8*math.cos(bearing)-vx/speed)
                    if speed>.55 or (0.<eta<1. and speed>.3):
                        self.flank_until=wall+1.25
                    self.trailing_until=ros+1.2
                    self.trailing=trailing
                    if permit and actual is not None:
                        gaze=wrap(actual+float(np.clip(wrap(trailing-actual),-.50,.50)))
                    else:
                        gaze=trailing
                    break
                if permit and actual is not None and ros<self.trailing_until and abs(wrap(actual-self.trailing))<.50:
                    # Offset the tilted scan to observe the corridor horizon.
                    gaze=wrap(actual+math.copysign(.47,wrap(self.trailing-bearing)))
            if self.goal_acquired and permit and actual is not None and planned is not None and ros<self.recheck_until and abs(wrap(actual-bearing))<.60 and abs(lead)<.25:
                gaze=wrap(actual+float(np.clip(wrap(bearing+self.recheck_bias-actual),-.50,.50)))
            target=current_yaw+wrap(gaze-aperture)
            if self.target_command is None:
                self.target_command=current_yaw
            self.target_command+=float(np.clip(target-self.target_command,-self.slew*dt,self.slew*dt))
            command=self.target_command
        visible,fov=ground_probes_visible(scan_rotation,scan_origin,robot,self.policy.target)
        self.last_diag={'permit':permit,'reason':reason,'policy':self.policy.state,
                        'goal_acquired':self.goal_acquired,'gimbal_feedback_rad':current_yaw,
                        'gimbal_target_rad':command,'aperture_rad':aperture,'look_rad':look,
                        'initial_alternate_target_rad':alternate.target if not self.goal_acquired else None,
                        'gaze_rad':gaze if self.policy.state!='failed' else None,
                        'look_source':source,'requested_rad':raw,'smoothed_rad':smooth,
                        'output_rad':authorized,'error_rad':wrap(self.policy.target-aperture),
                        'fov_deg':fov,'fov_ok':visible,'imu_gyro_rad_s':imu_gyro,
                        'raw_frames':measured['raw_frames'],'surface_frames':measured['surface_frames'],
                        'output_observation':measured}
        return permit,reason,command

    def output_permitted(self,heading,ros,robot,base_rotation,rotation,translation):
        if not self.gate_motion:
            return True
        if not self.goal_acquired or self.policy.state=='failed':
            return False
        scan_rotation=base_rotation@rotation@self.r_imu_scan
        scan_origin=robot+base_rotation@(translation+rotation@self.t_imu_scan)
        return self.observation(heading,ros,scan_rotation,scan_origin,robot)['permit']
