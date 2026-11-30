"""Supervise a requested control-zone visit in the isolated Gazebo cart simulation."""
import hashlib
import json
from pathlib import Path
import sys
import subprocess
import yaml

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from std_msgs.msg import UInt8MultiArray

from evaluate import Trial, case, main, out
from referee_2027 import FIELD, GAME, RFID, RefereeState


def write_marker(name, now):
    marker = out/(name+'.tmp')
    marker.write_text(json.dumps(now))
    marker.replace(out/(name+'.json'))


class ControlZoneDecision:
    def __init__(self):
        super().__init__()
        self.referee = RefereeState()
        self.create_subscription(UInt8MultiArray, 'referee/raw', self.on_referee, 20)
        data = json.loads(Path('/trial/zones.json').read_text())
        raster = Path('/trial/map/map-boundary-margin.pgm')
        if hashlib.sha256(raster.read_bytes()).hexdigest() != data['map_sha256']:
            raise RuntimeError('Control zones are calibrated to a different simulation map')
        self.zones = data['zones']
        self.selected = None
        self.last_tick = None
        params = yaml.safe_load(Path('/trial/pb/params/sentry_behavior.yaml').read_text())
        self.tree_id = params['pb2025_sentry_behavior_client']['ros__parameters']['target_tree']
        self.period = 1.0 / params['pb2025_sentry_behavior_server']['ros__parameters']['tick_frequency']
        tree_path = '/trial/pb/behavior_trees/' + self.tree_id + '.xml'
        self.tree = subprocess.Popen(['/trial/pb/sim_tree', tree_path, self.tree_id],
                                     text=True, stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def destroy_node(self):
        self.tree.stdin.close()
        self.tree.wait(timeout=3)
        self.tree.stdout.close()
        return super().destroy_node()

    def tree_request(self, now):
        if self.last_tick is not None and now-self.last_tick < self.period:
            return self.selected
        self.last_tick = now
        game = self.referee.latest[GAME][2]
        cart_ready = bool(self.odom and now-self.odom[-1][0] <= .2 and all(self.count.values()))
        self.tree.stdin.write(f"{game['phase']} {game['remaining_s']} {int(cart_ready)}\n")
        self.tree.stdin.flush()
        result = self.tree.stdout.readline().strip()
        if not result:
            raise RuntimeError('Default behavior tree exited')
        selected = None if result == 'wait' else tuple(map(float, result.split(';')))
        if selected != self.selected or not hasattr(self, 'first_tick_seen'):
            self.event('pb_tree_output', tree=self.tree_id, phase=game['phase'],
                       pose=selected, cart_ready=cart_ready)
        self.first_tick_seen = True
        self.selected = selected
        return selected

    def on_referee(self, msg):
        self.referee.update(bytes(msg.data), self.now())

    def check_goal(self, pose):
        x, y, yaw = pose
        if yaw != 0:
            return False
        goal = np.array([x, y])
        for name, zone in self.zones.items():
            if np.max(abs(goal-zone['map_center'])) < zone['size_m']/2:
                self.zone_name, self.zone = name, zone
                break
        else:
            return False
        if not self.zone['allowed_on_current_map']:
            return False
        position = np.asarray(goal)-case['start']
        radius = np.linalg.norm(case['chassis_polygon'],axis=1).max()
        margin = max(abs(np.asarray(goal)-self.zone['map_center']))+radius+self.zone['arrival_tolerance_m']
        if margin >= self.zone['size_m']/2:
            return False
        if self.static_clearance(position) < self.zone['required_static_clearance_m']:
            return False
        self.set_navigation_goal(position)
        return True

    def set_navigation_goal(self, position):
        self.goal = position

    def await_stop(self):
        stopped = None
        def still():
            nonlocal stopped
            if self.contacts:
                raise RuntimeError('Contact during stop')
            if not self.at_rest() or self.now() - self.odom[-1][0] > .2:
                stopped = None
                return False
            if stopped is None:
                stopped = self.now()
            return self.now()-stopped>=1.40
        self.spin_until(still, 12)

    def cancel_self(self, handle, feedback, reason):
        self.event('navigation_cancel', reason=reason)
        if not feedback.done():
            self.result(handle.cancel_goal_async())
            self.spin_until(feedback.done, 8)
        self.await_stop()
        self.event('protected_stop', reason=reason, action_status=feedback.result().status)

    def match_failure(self, now):
        if not self.referee.fresh(now):
            return 'referee_stale'
        if not self.referee.running(now):
            return 'not_running'
        return None

    def run(self):
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('This entry runs under Gazebo simulation time')
        self.spin_until(lambda: self.odom and all(self.count.values()), 45)
        for server in ('planner_server','controller_server','velocity_smoother','behavior_server','bt_navigator'):
            self.active(server)
        self.spin_until(self.navigator.server_is_ready, 6)
        self.event('ready')
        write_marker('receiver-ready', self.now())
        self.spin_until(lambda: self.referee.fresh(self.now()), 6)
        self.event('referee_received', phase=self.referee.latest[GAME][2]['phase'])
        def tree_has_goal():
            return self.referee.fresh(self.now()) and self.tree_request(self.now()) is not None
        self.spin_until(tree_has_goal, 12)
        pose = self.selected
        if not self.check_goal(pose):
            self.event('zone_blocked', pose=pose)
            return
        self.event('match_running')
        self.event('zone_goal_sent', zone=self.zone_name, goal_map=pose[:2], source=self.tree_id)
        handle = self.send_goal(self.goal)
        feedback = handle.get_result_async()
        write_marker('scene-start', self.now())
        started = self.now()
        while not feedback.done():
            rclpy.spin_once(self, timeout_sec=.03)
            if self.contacts:
                self.cancel_self(handle, feedback, 'contact')
                raise RuntimeError('Gazebo contact recorded')
            reason = self.match_failure(self.now())
            if reason is not None:
                self.cancel_self(handle, feedback, reason)
                return
            if self.tree_request(self.now()) != pose:
                self.cancel_self(handle, feedback, 'tree_goal_changed')
                return
            if self.now()-started>80:
                self.cancel_self(handle, feedback, 'navigation_timeout')
                raise RuntimeError('Navigation did not reach the zone')
        if feedback.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('Nav2 did not reach the control zone')
        self.await_stop()
        if np.linalg.norm(self.odom[-1][1]-self.goal) > self.zone['arrival_tolerance_m']:
            raise RuntimeError('Stopped pose is outside the designated goal tolerance')
        arrived = self.now()
        self.event('zone_arrived', zone=self.zone_name)
        rfid_confirmed = False
        while self.now()-arrived<9:
            rclpy.spin_once(self, timeout_sec=.03)
            now = self.now()
            if self.contacts:
                raise RuntimeError('Contact while parked in the control zone')
            reason = self.match_failure(now)
            if reason is not None:
                self.event('protected_stop', reason=reason, action_status=GoalStatus.STATUS_SUCCEEDED)
                return
            rfid = self.referee.latest[RFID]
            if not rfid_confirmed and rfid[0]>arrived and rfid[2][self.zone_name]:
                self.event('rfid_confirmed', zone=self.zone_name)
                rfid_confirmed = True
            if self.referee.captured(self.zone_name, arrived, now):
                self.event('zone_captured', zone=self.zone_name,
                           owner=self.referee.latest[FIELD][2][self.zone_name]['owner'])
                return
        self.event('capture_unconfirmed', zone=self.zone_name)


class CaptureTrial(ControlZoneDecision, Trial):
    pass


if __name__ == '__main__':
    sys.exit(main(CaptureTrial))
