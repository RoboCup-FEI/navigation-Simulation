#!/usr/bin/env python3
# Vstup pre Super-LIO: surovy cloud Hesai (na casteri predneho Fairy) z Isaacu doplni o cas a kanal kazdeho bodu
# (timestamp, ring), v rovnakom rozlozeni ako driver Hesai (Super-LIO lidar_type 2).
#
# Isaac nekresli otacku plynulo, ale po kuskoch: kazdy render frame (render_dt) jeden
# 1/n otocky, cely z jednej pozy robota (podrobne v hesai_deskew.py). Cas bodu je preto cas
# jeho kusku, nie cas, ktory by podla azimutu mal skutocny lidar. Body su zoradene podla
# casu: Super-LIO berie prvy bod ako zaciatok a posledny ako koniec skenu.
# Berie sa len kazdy column_step-ty azimut: cely cloud (~520 kB) sa nezmesti do zdielanej
# pamate Fast DDS (512 kB) a Super-LIO ho odobera ako best effort, takze pri jazde
# prichadzalo o ~20 % skenov. Super-LIO body aj tak riedi voxelom.
# Fairy ma 96 kanalov, preto sa berie aj len kazdy ring_step-ty kanal. S parametrom box sa
# vyhodia body v kvadri robota (Fairy vidi vlastne telo a druhy lidar).
# Koniec skenu pada presne na vzorku IMU; casy su o TIME_MARGIN posunute, aby ju Super-LIO
# pre zaokruhlenie nevynechalo (stratilo by 5 ms pohybu, pri otacani stupne za minutu).
# Skreslenie pohybom sa tu neopravuje, to robi Super-LIO podla IMU.
import math
from array import array

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

OUT = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'timestamp', 'ring'],
                'formats': ['<f4', '<f4', '<f4', '<f4', '<f8', '<u2'],
                'offsets': [0, 4, 8, 12, 16, 24], 'itemsize': 26})
FIELDS = [PointField(name=n, offset=OUT.fields[n][1], datatype=t, count=1) for n, t in (
    ('x', PointField.FLOAT32), ('y', PointField.FLOAT32), ('z', PointField.FLOAT32),
    ('intensity', PointField.FLOAT32), ('timestamp', PointField.FLOAT64),
    ('ring', PointField.UINT16))]

TIME_MARGIN = 1e-7


class HesaiLioPoints(Node):
    def __init__(self):
        super().__init__('hesai_lio_points')
        scan_hz = self.declare_parameter('scan_hz', 10.0).value
        self.render_dt = self.declare_parameter('render_dt', 0.02).value
        self.top_deg = self.declare_parameter('top_elevation_deg', 15.0).value
        self.step_deg = self.declare_parameter('elevation_step_deg', 2.0).value
        self.rings = self.declare_parameter('rings', 16).value
        self.column_step = self.declare_parameter('column_step', 2).value
        self.column_rad = math.radians(self.declare_parameter('azimuth_step_deg', 0.18).value)
        self.ring_step = self.declare_parameter('ring_step', 1).value
        # [x_min, x_max, y_min, y_max] v base_frame, same nuly = bez filtra
        self.box = self.declare_parameter('box', [0.0, 0.0, 0.0, 0.0]).value
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        reliable = self.declare_parameter('reliable', False).value
        self.mount = None
        self.tf = Buffer()
        if any(self.box):
            TransformListener(self.tf, self)
        self.chunks = max(1, round(1.0 / (scan_hz * self.render_dt)))
        self.pub = self.create_publisher(PointCloud2, 'points_out', 10)
        self.create_subscription(PointCloud2, 'points_in', self.on_cloud,
                                 5 if reliable else qos_profile_sensor_data)

    def on_cloud(self, m):
        fields = {f.name: f for f in m.fields}
        if m.is_bigendian or any(fields[a].datatype != PointField.FLOAT32 for a in 'xyz'):
            self.get_logger().error('expected little-endian float32 x, y, z', once=True)
            return
        n = m.width * m.height
        x, y, z = (np.ndarray((n,), '<f4', m.data, fields[a].offset, (m.point_step,)) for a in 'xyz')
        ok = np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
        if any(self.box):
            if self.mount is None:
                try:
                    t = self.tf.lookup_transform(self.base_frame, m.header.frame_id, Time()).transform
                except Exception:
                    return
                q = t.rotation
                # prve dva riadky matice rotacie a posun: staci x, y v base_frame
                self.mount = ((1 - 2 * (q.y ** 2 + q.z ** 2), 2 * (q.x * q.y - q.z * q.w),
                               2 * (q.x * q.z + q.y * q.w), t.translation.x),
                              (2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x ** 2 + q.z ** 2),
                               2 * (q.y * q.z - q.x * q.w), t.translation.y))
            bx, by = (a * x + b * y + c * z + d for a, b, c, d in self.mount)
            x0, x1, y0, y1 = self.box
            ok &= ~((bx > x0) & (bx < x1) & (by > y0) & (by < y1))
        elevation = np.degrees(np.arctan2(z, np.hypot(x, y)))
        ring = np.clip(np.rint((self.top_deg - elevation) / self.step_deg), 0, self.rings - 1)
        ok &= ring % self.ring_step == 0
        phi = np.mod(-np.arctan2(y, x), 2 * math.pi)
        ok[ok] = np.rint(phi[ok] / self.column_rad).astype(np.int64) % self.column_step == 0
        x, y, z, phi, ring = x[ok], y[ok], z[ok], phi[ok], ring[ok]
        if not len(x):
            return
        chunk = np.clip((phi / (2 * math.pi / self.chunks)).astype(np.int64), 0, self.chunks - 1)
        order = np.argsort(chunk, kind='stable')
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9

        out = np.zeros(len(x), OUT)
        out['x'], out['y'], out['z'] = x[order], y[order], z[order]
        out['timestamp'] = stamp - (self.chunks - chunk[order]) * self.render_dt + TIME_MARGIN
        out['ring'] = ring[order]

        msg = PointCloud2()
        msg.header.frame_id = m.header.frame_id
        msg.header.stamp = Time(nanoseconds=round(out['timestamp'][0] * 1e9)).to_msg()
        msg.height, msg.width = 1, len(out)
        msg.fields, msg.point_step, msg.row_step = FIELDS, OUT.itemsize, OUT.itemsize * len(out)
        msg.is_dense = True
        msg.data = array('B', out.tobytes())
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(HesaiLioPoints())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
