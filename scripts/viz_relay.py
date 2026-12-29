#!/usr/bin/env python3
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

HUSKIES = ['husky1', 'husky2', 'husky3']
# prefix: (tf topic, tf_static topic)
SOURCES = {ns: (f'/{ns}/tf', f'/{ns}/tf_static') for ns in HUSKIES}
SOURCES['arm1'] = ('/tf', '/tf_static')
SOURCES['arm2'] = ('/arm2/tf', '/arm2/tf_static')


class Relay(Node):
    def __init__(self):
        super().__init__('viz_relay')
        latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf = self.create_publisher(TFMessage, '/viz/tf', 100)
        self.tf_static = self.create_publisher(TFMessage, '/viz/tf_static', latched)
        self.static = {}
        for prefix, (tf, tf_static) in SOURCES.items():
            self.create_subscription(
                TFMessage, tf, lambda m, p=prefix: self.tf.publish(self.rename(m, p)), 100)
            self.create_subscription(
                TFMessage, tf_static, lambda m, p=prefix: self.on_static(m, p), latched)
        for ns in HUSKIES:
            pub = self.create_publisher(LaserScan, f'/viz/{ns}/scan', 10)
            self.create_subscription(
                LaserScan, f'/{ns}/scan',
                lambda m, p=ns, out=pub: self.on_scan(m, p, out), qos_profile_sensor_data)
        for arm in ('arm1', 'arm2'):
            t = TransformStamped()
            t.header.frame_id, t.child_frame_id = 'map', f'{arm}/world'
            t.transform.rotation.w = 1.0
            self.static[t.child_frame_id] = t
        self.tf_static.publish(TFMessage(transforms=list(self.static.values())))

    def rename(self, msg, prefix):
        for t in msg.transforms:
            if t.header.frame_id != 'map':
                t.header.frame_id = f'{prefix}/{t.header.frame_id}'
            t.child_frame_id = f'{prefix}/{t.child_frame_id}'
        return msg

    def on_static(self, msg, prefix):
        for t in self.rename(msg, prefix).transforms:
            self.static[t.child_frame_id] = t
        self.tf_static.publish(TFMessage(transforms=list(self.static.values())))

    def on_scan(self, msg, prefix, out):
        msg.header.frame_id = f'{prefix}/{msg.header.frame_id}'
        out.publish(msg)


rclpy.init()
rclpy.spin(Relay())
