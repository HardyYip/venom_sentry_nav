#!/usr/bin/env python3
"""Small ROS2 operator stop panel that can stay next to RViz2."""
import sys
import time

from PyQt5.QtCore import QTimer, Qt
from PyQt5.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


class StopPanel(QWidget):
    def __init__(self, node):
        super().__init__()
        self.node = node
        self.client = node.create_client(SetBool, '/rmul_demo/emergency_stop')
        self.pending = None
        self.request_time = 0.
        self.pending_stop = False
        self.state = None
        self.setWindowTitle('RMUL 软件急停')
        self.setWindowFlags(Qt.Window | Qt.WindowStaysOnTopHint)
        self.resize(310, 230)
        layout = QVBoxLayout(self)
        self.indicator = QLabel('正在连接机器人')
        self.indicator.setAlignment(Qt.AlignCenter)
        self.indicator.setStyleSheet('font-size: 16px; font-weight: bold; padding: 8px;')
        layout.addWidget(self.indicator)
        self.stop_button = QPushButton('急停 / STOP')
        self.stop_button.setMinimumHeight(82)
        self.stop_button.setStyleSheet(
            'QPushButton {background:#bd2227; color:white; font-size:25px; font-weight:bold; border:2px solid #e35050; border-radius:8px;}'
            'QPushButton:pressed {background:#80161c;}')
        self.stop_button.clicked.connect(lambda: self.request(True))
        layout.addWidget(self.stop_button)
        self.release_button = QPushButton('解除急停')
        self.release_button.setMinimumHeight(43)
        self.release_button.clicked.connect(lambda: self.request(False))
        layout.addWidget(self.release_button)
        self.detail = QLabel('等待急停服务')
        self.detail.setWordWrap(True)
        layout.addWidget(self.detail)
        qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub = node.create_subscription(Bool,'/rmul_demo/emergency_stop_state',self.on_state,qos)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_ros)
        self.timer.start(30)

    def on_state(self,msg):
        self.state=msg.data
        self.indicator.setText('软件急停已锁存' if msg.data else '软件急停已解除')
        self.indicator.setStyleSheet('font-size: 16px; font-weight:bold; padding:8px; color:'+('#bd2227' if msg.data else '#237c3d')+';')

    def request(self,stop):
        if not self.client.service_is_ready():
            self.detail.setText('未连接急停服务，请检查 ROS2 通信')
            return
        if self.pending is not None and not self.pending.done():
            if not stop:
                return
            # An emergency request must never wait behind a pending release.
        request=SetBool.Request()
        request.data=stop
        self.pending_stop=stop
        self.pending=self.client.call_async(request)
        self.request_time=time.monotonic()
        self.detail.setText('已发送急停，等待确认' if stop else '等待解除确认')

    def update_ros(self):
        rclpy.spin_once(self.node,timeout_sec=0)
        ready=self.client.service_is_ready()
        if not ready:
            self.indicator.setText('急停服务未连接')
            self.release_button.setEnabled(False)
        else:
            self.release_button.setEnabled(self.state is True and
                                           (self.pending is None or self.pending.done()))
        if self.pending is None:
            return
        if self.pending.done():
            try:
                result=self.pending.result()
                self.detail.setText(result.message if not result.success else
                                    ('零速输出已锁存，导航目标已发出取消请求。' if self.pending_stop else '解除成功，请重新选点。'))
            except Exception as error:
                self.detail.setText('服务调用失败：'+str(error))
            self.pending=None
        elif time.monotonic()-self.request_time>1.5:
            self.detail.setText('尚未收到机器人确认，请确认网络并使用现场急停。')


def main():
    app=QApplication(sys.argv)
    rclpy.init()
    node=Node('rmul_operator_stop_panel')
    panel=StopPanel(node)
    panel.show()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()

