#!/usr/bin/env python3
# Vyhodi z point cloudu body vo vnutri kvadra robota (odrazy od vlastneho tela).
# Lidar Fairy na casteri sedi tesne nad hornou doskou a luce smerom dole ju trafia;
# pointcloud_to_laserscan by z nich spravil prekazky pri tele robota a costmapa by ich
# nie vzdy zmazala (bunky na okraji footprintu). Kvader je v base_frame, cez celu vysku.
# Montaz senzora sa nacita z TF raz (staticka).
#
# Zaroven opravuje casovanie RTX lidaru, rovnako ako hesai_deskew.py (tam je popis):
# otacka sa renderuje po kuskoch z roznych poz robota a posle sa naraz s jednou peciatkou,
# takze pri otacani sa prekazky v costmape "otacali s robotom". Kusok k je stary
# (n - k) * render_dt; body sa podla /odom presunu do pozy robota v case najnovsieho kusku.
# hesai_deskew.py pocita s vodorovnym lidarom, Fairy su sklopene, preto sa tu posuva az
# v base_frame. Vystup je v base_frame. Namerane pri 0.8 rad/s: chyba 4-5 cm, prepoctom < 1 cm.
import math

import numpy as np
import rclpy
from array import array
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class SelfFilter(Node):
    def __init__(self):
        super().__init__('self_filter')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # [x_min, x_max, y_min, y_max] v base_frame
        self.box = self.declare_parameter('box', [-0.66, 0.29, -0.39, 0.39]).value
        # [z_min, z_max] v base_frame: dalej idu len body v pase, ktory pouzije scan. Mensia
        # sprava sa po ceste nestrati (pointcloud_to_laserscan odobera best effort)
        self.band = self.declare_parameter('band', [-1000.0, 1000.0]).value
        scan_hz = self.declare_parameter('scan_hz', 10.0).value
        self.render_dt = self.declare_parameter('render_dt', 0.02).value
        self.chunks = max(1, round(1.0 / (scan_hz * self.render_dt)))
        self.odom = np.zeros((0, 4))  # t, x, y, yaw
        self.mount = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, 'points_out', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 50)
        # reliable: pri best effort sa z mracien (1.35 MB, 10 Hz) stratili dve tretiny
        self.create_subscription(PointCloud2, 'points_in', self.on_cloud, 2)

    def on_odom(self, m):
        t = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        p = m.pose.pose
        row = np.array([[t, p.position.x, p.position.y, yaw_of(p.orientation)]])
        self.odom = np.vstack([self.odom[-199:], row])

    def robot_pose(self, t):
        od = self.odom
        return (np.interp(t, od[:, 0], od[:, 1]), np.interp(t, od[:, 0], od[:, 2]),
                np.interp(t, od[:, 0], np.unwrap(od[:, 3])))

    def on_cloud(self, m):
        if len(self.odom) < 2:
            return
        if self.mount is None:
            try:
                tr = self.tf.lookup_transform(self.base_frame, m.header.frame_id, Time())
            except Exception:
                return
            t = tr.transform
            self.mount = (quat_matrix(t.rotation),
                          np.array([t.translation.x, t.translation.y, t.translation.z]))
        fields = {f.name: f for f in m.fields}
        if m.is_bigendian or any(fields[n].datatype != PointField.FLOAT32 for n in 'xyz'):
            self.get_logger().error('expected little-endian float32 x, y, z', once=True)
            return

        n = m.width * m.height
        p = np.stack([np.ndarray((n,), '<f4', m.data, fields[c].offset, (m.point_step,))
                      for c in 'xyz'], axis=1).astype(np.float64)
        rot, trans = self.mount
        q = p @ rot.T + trans
        x0, x1, y0, y1 = self.box
        keep = ~((q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] > y0) & (q[:, 1] < y1))
        keep &= (q[:, 2] >= self.band[0]) & (q[:, 2] <= self.band[1])

        q, p = q[keep], p[keep]

        # kusok otocky podla azimutu v ramci senzora (CW od +x)
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        t_out = stamp - self.render_dt
        phi = np.mod(-np.arctan2(p[:, 1], p[:, 0]), 2 * math.pi)
        chunk = np.clip((phi / (2 * math.pi / self.chunks)).astype(np.int64), 0, self.chunks - 1)
        # poza robota (x, y, yaw) v case kazdeho kusku a v case vystupu
        times = stamp - (self.chunks - np.arange(self.chunks)) * self.render_dt
        kx, ky, kth = self.robot_pose(times)
        ox, oy, oth = self.robot_pose(t_out)
        c, s = np.cos(kth - oth)[chunk], np.sin(kth - oth)[chunk]
        tx = (math.cos(oth) * (kx - ox) + math.sin(oth) * (ky - oy))[chunk]
        ty = (-math.sin(oth) * (kx - ox) + math.cos(oth) * (ky - oy))[chunk]
        out = np.stack([c * q[:, 0] - s * q[:, 1] + tx,
                        s * q[:, 0] + c * q[:, 1] + ty, q[:, 2]], axis=1).astype('<f4')

        msg = PointCloud2()
        ns = int(round(t_out * 1e9))
        msg.header.stamp.sec, msg.header.stamp.nanosec = ns // 10**9, ns % 10**9
        msg.header.frame_id = self.base_frame
        msg.height, msg.width = 1, len(out)
        msg.fields = [PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                      for i, a in enumerate('xyz')]
        msg.point_step, msg.row_step = 12, 12 * len(out)
        msg.is_dense = m.is_dense
        msg.data = array('B', out.tobytes())
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(SelfFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
