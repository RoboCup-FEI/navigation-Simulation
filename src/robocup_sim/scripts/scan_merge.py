#!/usr/bin/env python3
# Spoji /scan_front a /scan_rear castera do jedneho /scan pre slam_toolbox (berie len jeden).
# Oba scany su v base_link s rovnakymi uhlami a lidary sa renderuju naraz, takze staci
# v kazdom uhle vziat blizsi odraz. Nav2 cita oba scany zvlast (nav2_params_caster.yaml).
from array import array

import message_filters
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanMerge(Node):
    def __init__(self):
        super().__init__('scan_merge')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        subs = [message_filters.Subscriber(self, LaserScan, t, qos_profile=qos_profile_sensor_data)
                for t in ('/scan_front', '/scan_rear')]
        self.sync = message_filters.ApproximateTimeSynchronizer(subs, 5, 0.01)
        self.sync.registerCallback(self.on_scans)

    def on_scans(self, front, rear):
        if len(front.ranges) != len(rear.ranges):
            self.get_logger().error('front and rear scan differ in size', once=True)
            return
        front.ranges = array('f', np.fmin(np.asarray(front.ranges, dtype=np.float32),
                                          np.asarray(rear.ranges, dtype=np.float32)).tobytes())
        front.intensities = array('f')
        self.pub.publish(front)


def main():
    rclpy.init()
    try:
        rclpy.spin(ScanMerge())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
