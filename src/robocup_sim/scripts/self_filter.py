#!/usr/bin/env python3
# Vyhodi z point cloudu body vo vnutri kvadra robota (odrazy od vlastneho tela).
# Lidar Fairy na casteri sedi tesne nad hornou doskou a luce smerom dole ju trafia;
# pointcloud_to_laserscan by z nich spravil prekazky pri tele robota a costmapa by ich
# nie vzdy zmazala (bunky na okraji footprintu). Kvader je v base_frame, cez celu vysku.
# Montaz senzora sa nacita z TF raz (staticka), body sa neposuvaju, len sa vyberu.
import numpy as np
import rclpy
from array import array
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class SelfFilter(Node):
    def __init__(self):
        super().__init__('self_filter')
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # [x_min, x_max, y_min, y_max] v base_frame
        self.box = self.declare_parameter('box', [-0.66, 0.29, -0.39, 0.39]).value
        self.mount = None
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(PointCloud2, 'points_out', 10)
        self.create_subscription(PointCloud2, 'points_in', self.on_cloud, qos_profile_sensor_data)

    def on_cloud(self, m):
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
        rows = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        p = np.stack([np.ndarray((n,), '<f4', m.data, fields[c].offset, (m.point_step,))
                      for c in 'xyz'], axis=1).astype(np.float64)
        rot, trans = self.mount
        q = p @ rot.T + trans
        x0, x1, y0, y1 = self.box
        keep = ~((q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] > y0) & (q[:, 1] < y1))

        out = rows[keep]
        m.height, m.width = 1, len(out)
        m.row_step = m.point_step * m.width
        m.data = array('B', out.tobytes())
        self.pub.publish(m)


def main():
    rclpy.init()
    try:
        rclpy.spin(SelfFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
