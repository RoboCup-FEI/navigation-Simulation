#!/usr/bin/env python3
# Oprava casovania Hesai z Isaacu. RTX lidar vyrenderuje v kazdom render frame
# (render_dt) len kusok otocky s pozou robota z toho framu a celu otocku posle az
# frame po poslednom kusku s peciatkou casu odoslania. Kusok k (k-ty 1/n otocky v
# smere CW od +x senzora, n = 1 / (scan_hz * render_dt)) je teda stary
# (n - k) * render_dt. Pri otacani su body premietnute cez TF v case peciatky
# pootocene o uhlovu rychlost krat tento vek (pri 0.8 rad/s az o 4-5 deg) a prekazky
# sa v costmape "otacaju s robotom". Node presunie body kazdeho kusku do pozy senzora
# v case najnovsieho kusku (podla /odom) a ten cas da do peciatky.
# Namerane na arene: posun -100/-80/-60/-40/-20 ms po kuskoch, po oprave ~0.
import math

import numpy as np
import rclpy
from array import array
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class HesaiDeskew(Node):
    def __init__(self):
        super().__init__('hesai_deskew')
        scan_hz = self.declare_parameter('scan_hz', 10.0).value
        self.render_dt = self.declare_parameter('render_dt', 0.02).value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.chunks = max(1, round(1.0 / (scan_hz * self.render_dt)))
        self.odom = np.zeros((0, 4))
        self.mount = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        # reliable: zvladne reliable aj best effort odberatelov
        self.pub = self.create_publisher(PointCloud2, 'points_out', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        self.create_subscription(PointCloud2, 'points_in', self.on_cloud, qos_profile_sensor_data)

    def on_odom(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p = m.pose.pose
        row = np.array([[t, p.position.x, p.position.y, yaw_of(p.orientation)]])
        self.odom = np.vstack([self.odom[-199:], row])

    def sensor_pose(self, t):
        od = self.odom
        yaw = np.unwrap(od[:, 3])
        x, y = (np.interp(t, od[:, 0], od[:, i]) for i in (1, 2))
        th = np.interp(t, od[:, 0], yaw)
        mx, my, myaw = self.mount
        return (x + math.cos(th) * mx - math.sin(th) * my,
                y + math.sin(th) * mx + math.cos(th) * my, th + myaw)

    def on_cloud(self, m):
        if self.mount is None:
            try:
                tr = self.tf.lookup_transform(self.base_frame, m.header.frame_id, Time())
            except Exception:
                return
            r = tr.transform
            self.mount = (r.translation.x, r.translation.y, yaw_of(r.rotation))
        if len(self.odom) < 2:
            return
        fields = {f.name: f for f in m.fields}
        if m.is_bigendian or any(fields[n].datatype != PointField.FLOAT32 for n in ('x', 'y')):
            self.get_logger().error('expected little-endian float32 x, y', once=True)
            return

        n = m.width * m.height
        data = np.frombuffer(m.data, dtype=np.uint8).copy()
        x = np.ndarray((n,), '<f4', data, fields['x'].offset, (m.point_step,))
        y = np.ndarray((n,), '<f4', data, fields['y'].offset, (m.point_step,))
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        t_out = stamp - self.render_dt
        sx, sy, sth = self.sensor_pose(t_out)

        phi = np.mod(-np.arctan2(y, x), 2 * math.pi)
        chunk = np.clip((phi / (2 * math.pi / self.chunks)).astype(np.int64), 0, self.chunks - 1)
        for k in range(self.chunks - 1):
            sel = chunk == k
            kx, ky, kth = self.sensor_pose(stamp - (self.chunks - k) * self.render_dt)
            d = kth - sth
            c, s = math.cos(d), math.sin(d)
            # posun senzora z casu kusku do casu t_out, v ramci senzora v t_out
            tx = math.cos(sth) * (kx - sx) + math.sin(sth) * (ky - sy)
            ty = -math.sin(sth) * (kx - sx) + math.cos(sth) * (ky - sy)
            px, py = x[sel], y[sel]
            x[sel] = c * px - s * py + tx
            y[sel] = s * px + c * py + ty

        m.data = array('B', data.tobytes())
        ns = int(round(t_out * 1e9))
        m.header.stamp.sec, m.header.stamp.nanosec = ns // 10**9, ns % 10**9
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(HesaiDeskew())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
