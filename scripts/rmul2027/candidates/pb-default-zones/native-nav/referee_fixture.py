"""Two-rate field-state and RFID simulator for the local, unarmed CAD cart."""
import json
from pathlib import Path
import struct
import sys

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt8MultiArray

from referee_2027 import FIELD, GAME, RFID, ZONE_ORDER, crc8, crc16


def frame(command, payload, sequence):
    header = struct.pack('<BHB', 0xa5, len(payload), sequence)
    body = header + bytes([crc8(header)]) + struct.pack('<H', command) + payload
    return body + struct.pack('<H', crc16(body))


class Fixture(Node):
    def __init__(self, out):
        super().__init__('referee_sim_fixture')
        self.out = out
        self.case = json.loads((out/'case.json').read_text())
        self.zones = json.loads((out/'zones.json').read_text())['zones']
        self.sequence = 0
        self.progress = dict.fromkeys(ZONE_ORDER, 0)
        self.xy = None
        self.log = (out/'referee-source.jsonl').open('w', buffering=1)
        self.binary = (out/'referee-capture.bin').open('wb')
        self.pub = self.create_publisher(UInt8MultiArray, 'referee/raw', 20)
        self.create_subscription(Odometry, '/cart/odom', self.odom, qos_profile_sensor_data)
        self.create_timer(1.0, self.match_and_field)
        self.create_timer(1.0/3, self.rfid)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def odom(self, msg):
        p = msg.pose.pose.position
        self.xy = np.array([p.x, p.y])+self.case['start']

    def state(self):
        ready = self.out/'receiver-ready.json'
        dispatch = self.out/'scene-start.json'
        phase = 4 if ready.is_file() and self.now()-json.loads(ready.read_text())>=2 else 0
        if dispatch.is_file() and self.now()-json.loads(dispatch.read_text())>=1.15:
            if self.case['scenario']=='loss':
                return None
            if self.case['scenario']=='finished':
                return 5
        return phase

    def detections(self, phase):
        if phase != 4 or self.xy is None or self.case['scenario']=='rfid_missing':
            return dict.fromkeys(ZONE_ORDER, False)
        return {name: bool(np.max(np.abs(self.xy-self.zones[name]['map_center']))<=self.zones[name]['size_m']/2)
                for name in ZONE_ORDER}

    def send(self, command, payload):
        raw = frame(command, payload, self.sequence)
        self.sequence = (self.sequence+1) % 256
        msg = UInt8MultiArray()
        msg.data = list(raw)
        self.pub.publish(msg)
        self.log.write(json.dumps({'stamp':self.now(), 'frame':raw.hex()})+'\n')
        self.binary.write(raw)
        self.binary.flush()

    def match_and_field(self):
        phase = self.state()
        if phase is None:
            return
        self.send(GAME, struct.pack('<BHQ', phase << 4 | 4, 300, 0))
        flags = 0
        for index, (name, active) in enumerate(self.detections(phase).items()):
            self.progress[name] = min(5, self.progress[name]+1) if active else max(0, self.progress[name]-1)
            flags |= int(active) << (16+4*index)
            flags |= int(self.progress[name]==5) << (18+4*index)
        self.send(FIELD, struct.pack('<II', 0, flags))

    def rfid(self):
        phase = self.state()
        if phase is not None:
            fields = self.detections(phase)
            flags = sum(int(fields[name]) << (11+i) for i,name in enumerate(ZONE_ORDER))
            self.send(RFID, struct.pack('<IH', flags, 0))


if __name__ == '__main__':
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    node = Fixture(Path(sys.argv[1]))
    try:
        rclpy.spin(node)
    finally:
        node.binary.close()
        node.log.close()
        node.destroy_node()
