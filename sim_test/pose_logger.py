#!/usr/bin/env python3
"""Logs the robot pose (TF map -> robot_1) and the planned path while a test runs: pose_logger.py out_prefix"""
import csv, math, sys, time
import rclpy
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class Logger(Node):
    def __init__(self, prefix):
        super().__init__('pose_logger')
        self.buf = Buffer(); TransformListener(self.buf, self)
        self.out = csv.writer(open(prefix + '_poses.csv', 'w')); self.out.writerow(['t', 'x', 'y', 'yaw'])
        self.prefix = prefix; self.t0 = time.time()
        self.create_subscription(Path, 'robot_1/path', self.path, 10)
        self.create_timer(0.05, self.tick)

    def path(self, msg):
        with open(self.prefix + '_path.csv', 'w') as f:
            w = csv.writer(f); w.writerow(['x', 'y'])
            for p in msg.poses: w.writerow([p.pose.position.x, p.pose.position.y])

    def tick(self):
        try:
            t = self.buf.lookup_transform('map', 'robot_1', rclpy.time.Time())
        except Exception:
            return
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.out.writerow([round(time.time() - self.t0, 3), t.transform.translation.x, t.transform.translation.y, yaw])


rclpy.init(); n = Logger(sys.argv[1])
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
