"""Drive a neutral cart with the archived Nav2 planner and controller in native Gazebo."""
from collections import deque
from pathlib import Path
import json
import math
import sys
import time

import numpy as np
import yaml
from PIL import Image
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose, Spin
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from scipy.spatial.transform import Rotation
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

from passage_yield import select_refuge
from lidar_lane import LidarLane

out = Path(sys.argv[1])
case = json.loads((out/'navigation.json').read_text())
def stamp(msg): return msg.sec + msg.nanosec*1e-9
def rot(r,p,y):
    a,b,c,d,e,f=math.cos(r), math.sin(r), math.cos(p),math.sin(p),math.cos(y),math.sin(y)
    return np.array([[e*c,e*d*b-f*a,e*d*a+f*b],[f*c,f*d*b+e*a,f*d*a-e*b],[-d,c*b,c*a]])
def tf(parent,child,when):
    t=TransformStamped(); t.header.frame_id=parent;t.child_frame_id=child;t.header.stamp=when;t.transform.rotation.w=1.;return t

class Trial(Node):
    def __init__(self):
        super().__init__('cart_fixture')
        self.odom=deque(maxlen=300);self.lane=None
        self.dt_last=0.;self.count={'odin':0,'mid':0};self.returns={'odin':0,'mid':0}
        layout=Path('/trial/map/map-boundary-margin.yaml')
        meta=yaml.safe_load(layout.read_text())
        image=np.flipud(np.asarray(Image.open(layout.parent/meta['image']).convert('L')))
        prob=(255-image.astype(float))/255
        self.base=np.where(prob>meta['occupied_thresh'],100,np.where(prob<meta['free_thresh'],0,-1)).astype('int8')
        from scipy.ndimage import distance_transform_edt
        self.static_dist = distance_transform_edt(self.base == 0) * meta['resolution']
        self.origin=np.asarray(meta['origin'][:2])-np.asarray(case['start'])
        self.res=meta['resolution'];self.contacts=0;self.peak=0.;self.peak_cmd=0.;self.commands=[]
        self.ego_history=[];self.speed_history=[];self.measured_speed=0.;self.yaw_rate=0.;self.angular_cmd=0.
        self.route=case.get("goals") or [{"name": "start", "xy": [0., 0.]}]
        self.goal=np.array(self.route[0]["xy"])
        self.last_cmd=math.inf;self.map_sent=False
        self.samples=[];self.plan_count=0;self.trace=(out/'trace.jsonl').open('w')
        self.lidar_log=(out/'lidar-lane.jsonl').open('w', buffering=1)
        self.broadcaster=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        when=self.get_clock().now().to_msg()
        transforms=[tf('map','odom',when),tf('base_link','base_footprint',when)]
        for key,pose in case['poses'].items():
            frame='odin_scan' if key=='odin' else 'front_mid360_scan'
            t=tf('base_link',frame,when)
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=pose[:3]
            q=Rotation.from_euler('xyz',pose[3:]).as_quat()
            t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q)
            transforms.append(t)
        self.static.sendTransform(transforms)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.empty_pub=self.create_publisher(OccupancyGrid,'map',qos)
        self.cloud_pub={}
        for key,topic in [('odin','odin/obstacles'),('mid','mid/geometric_obstacles')]:
            self.cloud_pub[key]=self.create_publisher(PointCloud2,topic,qos_profile_sensor_data)
            self.create_subscription(PointCloud2,'/'+key+'/scan/points',lambda msg,k=key:self.cloud(k,msg),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/cart/odom',self.pose,qos_profile_sensor_data)
        self.create_subscription(Contacts,'/world/navigation/model/cart/link/body/sensor/contacts/contact',self.touch,qos_profile_sensor_data)
        self.create_subscription(Twist,'/cart/cmd',self.command,10)
        self.create_timer(.15,self.publish_map)
        self.navigator=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.spinner=ActionClient(self,Spin,'spin')
        self.create_subscription(NavPath,'plan',self.new_plan,10)
    def static_clearance(self, xy):
        col, row = np.floor((xy - self.origin) / self.res).astype(int)
        if not (0 <= row < self.static_dist.shape[0] and 0 <= col < self.static_dist.shape[1]):
            return 0.0
        return float(self.static_dist[row, col])

    def new_plan(self,m):
        if m.poses:self.plan_count+=1
    def event(self,name,**fields):
        self.trace.write(json.dumps({'event':name,'time':self.now(),**fields})+'\n');self.trace.flush()
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def command(self,m):
        self.commands.append([self.now(),m.linear.x,m.linear.y])
        self.angular_cmd=abs(m.angular.z)
        self.last_cmd=math.hypot(m.linear.x,m.linear.y);self.peak_cmd=max(self.peak_cmd,self.last_cmd)
    def touch(self, msg):
        for contact in msg.contacts:
            self.contacts += 1
            self.event('contact', stamp=stamp(msg.header.stamp),
                       collision1={'name': contact.collision1.name, 'id': contact.collision1.id},
                       collision2={'name': contact.collision2.name, 'id': contact.collision2.id},
                       positions=[[p.x, p.y, p.z] for p in contact.positions],
                       depths=list(contact.depths),
                       ego_speed=self.measured_speed)

    def pose(self,m):
        pos=m.pose.pose.position;q=m.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        x=np.array([pos.x,pos.y]);t=stamp(m.header.stamp)
        self.odom.append((t,x,yaw))
        self.ego_history.append([t, *x, yaw])
        self.yaw_rate=abs(m.twist.twist.angular.z)
        tr=tf('odom','base_link',m.header.stamp);tr.transform.translation.x=pos.x;tr.transform.translation.y=pos.y;tr.transform.rotation=q
        self.broadcaster.sendTransform(tr)
        self.measured_speed=math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y)
        self.peak=max(self.peak,self.measured_speed)
        self.speed_history.append([t, *x, self.measured_speed])
        if t-self.dt_last>.19:
            self.dt_last=t; self.samples.append([t,*x,self.measured_speed,self.last_cmd])
    def cloud(self,key,m):
        if not self.odom: return
        when=stamp(m.header.stamp);t,x,yaw=min(self.odom,key=lambda o:abs(o[0]-when))
        if abs(t-when)>.18:return
        dt=np.dtype({'names':['x','y','z'],'formats':['<f4']*3,'offsets':[next(f.offset for f in m.fields if f.name==k) for k in ('x','y','z')],'itemsize':m.point_step})
        points=np.frombuffer(m.data,dtype=dt)[::4]
        xyz=np.stack([points[k] for k in ('x','y','z')],axis=1)
        xyz=xyz[np.isfinite(xyz).all(axis=1)]
        pose=case['poses'][key];body=xyz@rot(*pose[3:]).T+pose[:3]
        body=body[(body[:,2]>.13)&(body[:,2]<1.8)&(np.max(np.abs(body[:,:2]),axis=1)<10)]
        body=body[(np.abs(body[:,0])>.32)|(np.abs(body[:,1])>.28)]
        xy=body[:,:2]@rot(0,0,yaw)[:2,:2].T+x
        idx=np.floor((xy-self.origin)/self.res).astype(int)
        self.count[key]+=1;self.returns[key]+=len(xy)
        if len(xy):
            _,ids=np.unique(idx,axis=0,return_index=True);xy=xy[ids];body=body[ids]
        if self.lane is not None:
            hit = self.lane.observe(key, when, xy)
            row = {'source': key, 'stamp': when, 'cluster': vars(hit) if hit is not None else None}
            self.lidar_log.write(json.dumps(row) + '\n')
        arr=np.ones((len(xy),4),dtype='<f4');arr[:,:2]=xy;arr[:,2]=body[:,2]
        cloud=PointCloud2();cloud.header.frame_id='map';cloud.header.stamp=m.header.stamp;cloud.height=1;cloud.width=len(arr)
        cloud.fields=[PointField(name=n,offset=i*4,datatype=PointField.FLOAT32,count=1) for i,n in enumerate(('x','y','z','intensity'))]
        cloud.point_step=16;cloud.row_step=16*len(arr);cloud.is_dense=True;cloud.data=arr.tobytes();self.cloud_pub[key].publish(cloud)
    def publish_map(self):
        m=OccupancyGrid();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg()
        m.info.height,m.info.width=self.base.shape;m.info.resolution=self.res;m.info.origin.position.x=float(self.origin[0]);m.info.origin.position.y=float(self.origin[1]);m.info.origin.orientation.w=1.
        from array import array
        if not self.map_sent:
            m.data=array('b',self.base.tobytes());self.empty_pub.publish(m);self.map_sent=True
    def spin_until(self,test,limit):
        end=time.monotonic()+limit
        while not test():
            if time.monotonic()>=end:raise TimeoutError('timeout '+str(test))
            rclpy.spin_once(self,timeout_sec=.03)
    def result(self,f,timeout=5):
        self.spin_until(f.done,timeout)
        return f.result()
    def active(self,name):
        cli=self.create_client(GetState,name+'/get_state')
        until=time.monotonic()+45
        while time.monotonic()<until:
            if cli.wait_for_service(timeout_sec=.1):
                ans=self.result(cli.call_async(GetState.Request()))
                if ans.current_state.label=='active':return
            rclpy.spin_once(self,timeout_sec=.1)
        raise RuntimeError(name+' lifecycle activation failed')
    def send_goal(self, xy):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = map(float, xy)
        goal.pose.pose.orientation.w = 1.0
        handle = self.result(self.navigator.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('NavigateToPose rejected')
        return handle

    def save_evidence(self):
        (out/'cad-ego-odom.json').write_text(json.dumps(self.ego_history))
        (out/'speed-odom.json').write_text(json.dumps(self.speed_history))
        self.lidar_log.close()

    def at_rest(self):
        return max(self.measured_speed, self.last_cmd, self.yaw_rate, self.angular_cmd) < .03

    def scan_passage(self, radius):
        pose_stamp, position, yaw = self.odom[-1]
        if self.now() - pose_stamp > .20 or not self.at_rest():
            raise RuntimeError('Refuge pose is not stationary and fresh')
        lane_offset = float((position - self.lane.start) @ self.lane.lateral)
        if abs(lane_offset) < 2 * radius + .15 or self.static_clearance(position) < radius + .15:
            raise RuntimeError('Insufficient refuge clearance for a scan turn')
        view = -math.copysign(1, lane_offset) * self.lane.lateral
        heading_error = math.atan2(view[1], view[0]) - yaw
        angle = math.atan2(math.sin(heading_error), math.cos(heading_error))
        if abs(angle) < .15:
            raise RuntimeError('The refuge already faces the unobserved passage')
        self.spin_until(self.spinner.server_is_ready, 3)
        goal = Spin.Goal()
        goal.target_yaw = float(angle)
        goal.time_allowance.sec = 8
        self.event('rescan_started', heading_change_rad=angle)
        handle = self.result(self.spinner.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('Nav2 refused the refuge scan turn')
        result = handle.get_result_async()
        try:
            self.spin_until(lambda: result.done() or self.contacts, 20)
            if self.contacts or result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError('Refuge scan turn blocked')
            self.event('rescan_finished', yaw=self.odom[-1][2])
        finally:
            if not result.done():
                handle.cancel_goal_async()

    def run(self):
        self.spin_until(lambda: self.odom and all(self.count.values()), 45)
        hull = np.asarray(case['chassis_polygon'])
        radius = np.linalg.norm(hull, axis=1).max()
        self.lane = LidarLane(self.odom[-1][1], self.goal, self.origin, self.static_dist, self.res, radius)
        for name in ['planner_server','controller_server','velocity_smoother','behavior_server','bt_navigator']:
            self.active(name)
        ready_time = self.now()
        self.spin_until(lambda: self.now()-ready_time >= 2., 12)
        self.spin_until(self.navigator.server_is_ready, 6)
        topics = {name for name, _ in self.get_topic_names_and_types()}
        if '/box/odom' in topics or '/box/cmd' in topics:
            raise RuntimeError('Opponent ground truth is visible in the navigation domain')
        self.event('ready', clouds=dict(self.count), opponent_topics_visible=False)

        for index, leg in enumerate(self.route):
            self.goal = np.asarray(leg['xy'])
            if index:
                self.lane = LidarLane(self.odom[-1][1], self.goal, self.origin, self.static_dist, self.res, radius)
                began = self.now()
                self.spin_until(lambda: self.now() - began >= .35, 5)
            self.navigate_leg(hull, radius, leg['name'], first=(index == 0))

    def navigate_leg(self, hull, radius, name, first):
        obstacle = self.lane.occupied_ahead(self.now())
        start = self.now()
        if first:
            marker = out / 'scene-start.tmp'
            marker.write_text(json.dumps(start))
            marker.replace(out / 'scene-start.json')
            self.event('scene_start')
        self.event('leg_started', leg=name, goal=self.goal.tolist())
        refuge = None
        if obstacle is not None:
            sensor, observation = obstacle
            def is_approaching():
                return self.lane.approaching(sensor, observation, self.now())

            self.spin_until(lambda: is_approaching() or self.now() - start >= .46, 5)
            if is_approaching():
                refuge = select_refuge(self.odom[-1][1], self.goal, self.lane.position(observation),
                                       hull, self.static_clearance, self.res)
                if refuge is not None:
                    self.event('yield_started', source=sensor, scan_stamp=observation.stamp,
                               obstacle_along=observation.along, returns=observation.cells,
                               refuge=refuge.tolist())
            else:
                self.event('lidar_no_approach_confirmed', source=sensor)
        handle = self.send_goal(refuge if refuge is not None else self.goal)
        feedback = handle.get_result_async()
        stopped = None
        rescan_finished = -math.inf
        try:
            while self.now() - start < 100:
                rclpy.spin_once(self, timeout_sec=.03)
                now = self.now()
                if self.contacts:
                    raise RuntimeError('Gazebo contact recorded')
                if not feedback.done():
                    continue
                status = feedback.result().status
                if status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError('NavigateToPose status ' + str(status))
                if stopped is None:
                    stopped = now
                    self.event('refuge_reached' if refuge is not None else 'goal_response', status=status, leg=name)
                ego_stopped = self.at_rest()
                if refuge is not None:
                    clearance = self.lane.settled_near_passage(now, observation.along, after=rescan_finished)
                    if ego_stopped and clearance is not None:
                        sensor, observed = clearance
                        self.event('yield_completed', source=sensor, scan_stamp=observed.stamp,
                                   obstacle_along=observed.along, returns=observed.cells)
                        handle = self.send_goal(self.goal)
                        feedback = handle.get_result_async()
                        refuge = None
                        stopped = None
                    elif (ego_stopped and rescan_finished == -math.inf and now - stopped >= 2.5
                          and self.lane.obstacle_unseen(now, .65)):
                        self.scan_passage(radius)
                        rescan_finished = self.now()
                    elif now - stopped > 10.0:
                        raise TimeoutError('No fresh lidar clearance confirmation at refuge')
                elif ego_stopped and now - stopped >= 1.8:
                    distance = float(np.linalg.norm(self.odom[-1][1] - self.goal))
                    self.event('leg_completed', leg=name, goal_error_m=distance)
                    if len(self.route) == 1 and distance > .12:
                        raise RuntimeError('Goal reported outside the arrival tolerance')
                    return
            raise TimeoutError('did not reach goal')
        finally:
            if not feedback.done():
                handle.cancel_goal_async()


def main(node_class=Trial):
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    trial=node_class();error=None
    try:trial.run()
    except Exception as exc:error=repr(exc)
    finally:
        final=trial.odom[-1][1] if trial.odom else np.array([math.nan,math.nan])
        final_error=float(np.linalg.norm(final-trial.goal))
        stopped_seconds=0.
        if trial.samples:
            for sample in reversed(trial.samples):
                if sample[3]>=.03 or sample[4]>=.03:break
                stopped_seconds=trial.samples[-1][0]-sample[0]
        # Navigation logs only describe the ego controller and its sensors.
        report = dict(error=error, distance_to_goal=final_error, stop_seconds=stopped_seconds,
                      odom_peak=trial.peak, cmd_peak=trial.peak_cmd, contacts=trial.contacts,
                      cloud_frames=trial.count, obstacle_returns=trial.returns, plans=trial.plan_count)
        trial.save_evidence()
        (out/'commands.json').write_text(json.dumps(trial.commands))
        (out/'trajectory.json').write_text(json.dumps(trial.samples))
        (out/'navigation-result.json').write_text(json.dumps(report, indent=2))
        trial.trace.close()
        trial.destroy_node()
        rclpy.shutdown()
    return 0 if error is None else 1


if __name__ == '__main__':
    sys.exit(main())
