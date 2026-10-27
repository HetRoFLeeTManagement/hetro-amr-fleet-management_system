#!/usr/bin/env python3
"""tag_watch.py - print what the AprilTag detector sees, 2x per second, in plain numbers.

ahead  = distance straight out from the camera (m)
side   = left(-) / right(+) of the camera centre line (m)
angle  = how much the tag is turned relative to the camera (deg), 0 = facing the camera square-on
"""
import math, time, rclpy
from rclpy.node import Node
from isaac_ros_apriltag_interfaces.msg import AprilTagDetectionArray


class Watch(Node):
    def __init__(self):
        super().__init__('tag_watch')
        self.last = 0.0
        self.seen_any = time.monotonic()
        self.create_subscription(AprilTagDetectionArray, '/limo2/tag_detections', self.cb, 10)
        self.create_timer(1.0, self.idle)

    def cb(self, msg):
        if not msg.detections:
            return
        self.seen_any = time.monotonic()
        if time.monotonic() - self.last < 0.5:
            return
        self.last = time.monotonic()
        for d in msg.detections:
            p = d.pose.pose.pose.position
            q = d.pose.pose.pose.orientation
            # camera optical frame: z forward, x right, y down. Tag turn = rotation about the camera's y axis.
            r02 = 2 * (q.x * q.z + q.w * q.y)
            r22 = 1 - 2 * (q.x * q.x + q.y * q.y)
            angle = math.degrees(math.atan2(r02, r22))
            angle = (angle + 180) % 360 - 180
            if abs(angle) > 90:
                angle = angle - 180 if angle > 0 else angle + 180
            print(f'{d.family} id {d.id:3d} | ahead {p.z:5.3f} m | side {p.x:+6.3f} m | '
                  f'height {-p.y:+6.3f} m | angle {angle:+5.1f} deg', flush=True)

    def idle(self):
        if time.monotonic() - self.seen_any > 2.0:
            print('... no tag seen (show the whole tag, incl. its white border)', flush=True)
            self.seen_any = time.monotonic()


rclpy.init()
rclpy.spin(Watch())
