#!/usr/bin/env python3
"""Actuators of a Stewart platform as RViz markers.

robot_state_publisher moves base and top of the platform (URDF), but a leg depends on both ends (inverse kinematics),
so this node draws them. It reads the pose aEta from <state_topic> (x y z roll pitch yaw, as the URDF joints) and the
fixed transforms <base_frame> <- <neutral_frame> and <body_frame> <- <top_frame> once from /tf_static, then publishes,
per leg, the cylinder body (from the lower joint upwards) and the piston rod (from the upper joint downwards) as a
MarkerArray on <namespace>/legs. It does not listen to /tf (100 Hz from three publishers), which keeps the CPU load low.
Parameters: config/legs.yaml. Nothing is sent to the plant.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import Point, Pose, Quaternion
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import ColorRGBA
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException
from visualization_msgs.msg import Marker, MarkerArray

POSE = ("x", "y", "z", "roll", "pitch", "yaw")


def quat_z_to(u):
    """Quaternion that turns the z axis onto the unit vector u."""
    c = float(u[2])
    if c < -0.999999:
        return Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
    axis = np.array([-u[1], u[0], 0.0])           # z x u
    w = 1.0 + c
    n = math.sqrt(w * w + float(np.dot(axis, axis)))
    return Quaternion(x=axis[0] / n, y=axis[1] / n, z=axis[2] / n, w=w / n)


def transform_matrix(t):
    q, p = t.transform.rotation, t.transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), p.x],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), p.y],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), p.z],
        [0, 0, 0, 1]])


def pose_matrix(x, y, z, roll, pitch, yaw):
    """Body frame in the neutral frame, as in the PLC and the URDF: p = t + Rz(yaw) Ry(pitch) Rx(roll) p_body."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
        [-sp, cp * sr, cp * cr, z],
        [0, 0, 0, 1]])


class StewartLegs(Node):
    def __init__(self):
        super().__init__("stewart_legs")
        p = self.declare_parameter
        self.state_topic = p("state_topic", "/motionlab/em8000/state").value
        self.base_frame = p("base_frame", "em8000_base").value
        self.neutral_frame = p("neutral_frame", "em8000_neutral").value
        self.body_frame = p("body_frame", "em8000").value
        self.top_frame = p("top_frame", "em8000_top").value
        self.base = np.array(p("base_points", [0.0] * 18).value).reshape(6, 3)
        self.top = np.array(p("top_points", [0.0] * 18).value).reshape(6, 3)
        self.body = (p("body_length", 2.0).value, p("body_diameter", 0.2).value)
        self.rod = (p("rod_length", 2.0).value, p("rod_diameter", 0.1).value)
        rate = p("rate", 20.0).value

        self.tf = Buffer()
        static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(TFMessage, "/tf_static", self.on_tf_static, static_qos)
        self.static = None                            # (base <- neutral, body <- top)
        self.eta, self.stamp, self.t_eta = None, None, 0.0
        self.create_subscription(JointState, self.state_topic, self.on_state, qos_profile_sensor_data)
        self.pub = self.create_publisher(MarkerArray, "legs", 1)
        self.create_timer(1.0 / rate, self.cycle)
        self.colors = (ColorRGBA(r=0.55, g=0.58, b=0.62, a=1.0), ColorRGBA(r=0.85, g=0.86, b=0.88, a=1.0))

    def on_tf_static(self, msg):
        for t in msg.transforms:
            self.tf.set_transform_static(t, "tf_static")

    def on_state(self, msg):
        if len(msg.position) >= 6:
            pos = dict(zip(msg.name, msg.position)) if msg.name else dict(zip(POSE, msg.position))
            self.eta = [pos.get(n, 0.0) for n in POSE]
            self.stamp = msg.header.stamp
            self.t_eta = self.get_clock().now().nanoseconds * 1e-9

    def static_transforms(self):
        if self.static is None:
            try:
                a = self.tf.lookup_transform(self.base_frame, self.neutral_frame, Time())
                b = self.tf.lookup_transform(self.body_frame, self.top_frame, Time())
            except TransformException:
                return None
            self.static = (transform_matrix(a), transform_matrix(b))
        return self.static

    def marker(self, i, start, u, size, color):
        length, diameter = size
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = self.stamp
        m.ns = self.get_name()
        m.id = i
        m.type = Marker.CYLINDER
        m.action = Marker.ADD
        c = start + u * length / 2.0
        m.pose = Pose(position=Point(x=c[0], y=c[1], z=c[2]), orientation=quat_z_to(u))
        m.scale.x = m.scale.y = diameter
        m.scale.z = length
        m.color = color
        m.lifetime = Duration(seconds=1.0).to_msg()   # legs disappear when the pose stops coming
        return m

    def cycle(self):
        static = self.static_transforms()
        if static is None or self.eta is None or self.get_clock().now().nanoseconds * 1e-9 - self.t_eta > 1.0:
            return
        T = static[0] @ pose_matrix(*self.eta) @ static[1]
        top = (T[:3, :3] @ self.top.T).T + T[:3, 3]
        out = MarkerArray()
        for i, (b, p) in enumerate(zip(self.base, top)):
            d = p - b
            u = d / max(np.linalg.norm(d), 1e-9)
            out.markers.append(self.marker(2 * i, b, u, self.body, self.colors[0]))
            out.markers.append(self.marker(2 * i + 1, p, -u, self.rod, self.colors[1]))
        self.pub.publish(out)


def main():
    rclpy.init()
    node = StewartLegs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
