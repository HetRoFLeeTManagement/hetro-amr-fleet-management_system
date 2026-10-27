#!/usr/bin/env python3
"""Rotation-direction test, independent of odometry.

Cross-correlates the LiDAR range profile before/after a commanded rotation.
If the robot rotates CCW by theta, a world-fixed feature appears at a LOWER
robot-frame bearing, i.e. the profile shifts toward lower indices.
  shift < 0  => rotated CCW (correct for +wz under the ROS convention)
  shift > 0  => rotated CW  (INVERTED)
"""
import math, time, sys
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

NS='hiwonder2'; WZ=float(sys.argv[1]) if len(sys.argv)>1 else 0.4; DUR=2.0

class T(Node):
    def __init__(self):
        super().__init__('rottest'); self.scan=None
        self.create_subscription(LaserScan,f'/{NS}/scan',lambda m:setattr(self,'scan',m),
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)

def spin(n,s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)

def prof(s):
    a=np.array(s.ranges,dtype=float)
    a[~np.isfinite(a)]=0.0
    a[(a<s.range_min)|(a>s.range_max)]=0.0
    return a

rclpy.init(); n=T(); spin(n,3.0)
if n.scan is None: print("  NO SCAN"); sys.exit(1)
s=n.scan; inc=s.angle_increment
valid=[v for v in s.ranges if s.range_min<v<s.range_max and math.isfinite(v)]
print(f"  beams={len(s.ranges)} inc={inc:.5f} rad  min_range_seen={min(valid):.3f} m")
if min(valid) < 0.25:
    print(f"  ABORT: something is {min(valid):.2f} m away - too close to rotate safely")
    sys.exit(1)
p0=prof(s)
print(f"  commanding wz=+{WZ} rad/s for {DUR}s  (expect ~{math.degrees(WZ*DUR):.0f} deg CCW)")
t=Twist(); t.angular.z=WZ; e=time.time()+DUR
while time.time()<e:
    n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
t=Twist()
for _ in range(25): n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
spin(n,2.5)
p1=prof(n.scan)
n0=(p0-p0.mean()); n1=(p1-p1.mean())
cc=np.correlate(np.concatenate([n1,n1]), n0, mode='valid')[:len(p0)]
shift=int(np.argmax(cc))
if shift>len(p0)//2: shift-=len(p0)
deg=math.degrees(shift*inc)
print(f"  profile shift = {shift} beams = {deg:+.1f} deg")
print()
if abs(deg)<5:
    print("  INCONCLUSIVE - the robot barely moved")
elif deg<0:
    print(f"  => features moved to LOWER bearings: robot rotated CCW (LEFT)")
    print(f"  => +wz gave CCW. CORRECT under the ROS convention.")
else:
    print(f"  => features moved to HIGHER bearings: robot rotated CW (RIGHT)")
    print(f"  => +wz gave CW. ROTATION IS INVERTED.")
rclpy.shutdown()
