#!/usr/bin/env python3
# Super-LIO -> /odom a TF odom -> base_link.
#
# Super-LIO publikuje pozu IMU vo vlastnom ramci (/lio/imu/odom, pociatok = IMU pri
# inicializacii). Node ju cez montaz IMU (TF base_link -> imu_frame) prevedie na pozu
# base_link a splosti na x, y, yaw: robot jazdi po rovine a sum vysky a naklonu by len
# kazil costmapy. Rychlosti v twist su v ramci base_link.
#
# Pociatok odom je poza robota pri starte (0, 0, 0). V simulacii sa da nastavit
# initial_pose_topic: z neho sa JEDENKRAT zoberie startova poza, takze odom (a map zo
# slam_toolbox) splyva so suradnicami areny a sedia ciele zadane v nich. Dalej sa topic uz
# nepouziva. Vyska base_link nad zemou je base_height, alebo tiez zo startovej pozy.
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(r):
    return math.atan2(r[1, 0], r[0, 0])


class LioOdom(Node):
    def __init__(self):
        super().__init__('lio_odom')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.odom_frame = p('odom_frame', 'odom')
        self.base_frame = p('base_frame', 'base_link')
        self.imu_frame = p('imu_frame', 'livox_frame')
        self.base_height = p('base_height', 0.0)
        self.initial_topic = p('initial_pose_topic', '')
        self.start = None if self.initial_topic else (0.0, 0.0, 0.0)
        self.mount = None
        self.align = None

        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.broadcaster = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.start_sub = None
        if self.initial_topic:
            self.start_sub = self.create_subscription(
                Odometry, self.initial_topic, self.on_start, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/lio/imu/odom', self.on_lio, qos_profile_sensor_data)

    def on_start(self, m):
        if self.align is None:
            p = m.pose.pose.position
            self.start = (p.x, p.y, yaw_of(rotation(m.pose.pose.orientation)))
            self.base_height = p.z

    def on_lio(self, m):
        if self.mount is None:
            try:
                t = self.tf.lookup_transform(self.imu_frame, self.base_frame, Time()).transform
            except Exception:
                return
            # poza base_link v ramci IMU
            self.mount = (rotation(t.rotation),
                          np.array([t.translation.x, t.translation.y, t.translation.z]))
        if self.start is None:
            return
        r_imu = rotation(m.pose.pose.orientation)
        p = m.pose.pose.position
        lever = r_imu @ self.mount[1]
        pos = np.array([p.x, p.y, p.z]) + lever
        r = r_imu @ self.mount[0]
        yaw = yaw_of(r)

        if self.align is None:
            sx, sy, syaw = self.start
            d = syaw - yaw
            c, s = math.cos(d), math.sin(d)
            self.align = (c, s, sx - c * pos[0] + s * pos[1], sy - s * pos[0] - c * pos[1], d)
            if self.start_sub is not None:
                self.destroy_subscription(self.start_sub)
                self.start_sub = None
            self.get_logger().info(f'odometry from Super-LIO started at '
                                   f'({sx:.2f}, {sy:.2f}, {math.degrees(syaw):.1f} deg)')

        c, s, tx, ty, d = self.align
        v, w = m.twist.twist.linear, m.twist.twist.angular
        omega = r_imu @ np.array([w.x, w.y, w.z])
        vel = np.array([v.x, v.y, v.z]) + np.cross(omega, lever)
        cy, sy = math.cos(yaw), math.sin(yaw)

        out = Odometry()
        out.header.stamp = m.header.stamp
        out.header.frame_id = self.odom_frame
        out.child_frame_id = self.base_frame
        out.pose.pose.position.x = c * pos[0] - s * pos[1] + tx
        out.pose.pose.position.y = s * pos[0] + c * pos[1] + ty
        out.pose.pose.position.z = self.base_height
        out.pose.pose.orientation.z = math.sin((yaw + d) / 2)
        out.pose.pose.orientation.w = math.cos((yaw + d) / 2)
        out.twist.twist.linear.x = cy * vel[0] + sy * vel[1]
        out.twist.twist.linear.y = -sy * vel[0] + cy * vel[1]
        out.twist.twist.angular.z = float(omega[2])
        self.pub.publish(out)

        tr = TransformStamped()
        tr.header = out.header
        tr.child_frame_id = self.base_frame
        q = out.pose.pose
        tr.transform.translation.x = q.position.x
        tr.transform.translation.y = q.position.y
        tr.transform.translation.z = q.position.z
        tr.transform.rotation = q.orientation
        self.broadcaster.sendTransform(tr)


def main():
    rclpy.init()
    try:
        rclpy.spin(LioOdom())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
