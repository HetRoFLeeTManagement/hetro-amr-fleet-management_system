#!/usr/bin/env python3
"""Forward-direction test. Measures LiDAR front/rear BEFORE and AFTER a short
forward command. Forward motion => front range DECREASES, rear INCREASES.
Independent of odometry, which is the thing under suspicion."""
import math, time, statistics, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

NS="hiwonder2"; V=0.10; DUR=3.0

class T(Node):
    def __init__(self):
        super().__init__('dirtest')
        self.scan=None; self.odom=None; self.odom_x=[]
        self.create_subscription(LaserScan,f'/{NS}/scan',self._s,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(Odometry,f'/{NS}/odom_raw',self._o,10)
        self.pub=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)
    def _s(self,m): self.scan=m
    def _o(self,m): self.odom=m
    def sector(self,center,half=0.20):
        s=self.scan; out=[]
        for i,v in enumerate(s.ranges):
            if not (s.range_min<v<s.range_max) or math.isinf(v) or math.isnan(v): continue
            a=s.angle_min+i*s.angle_increment
            if abs(math.atan2(math.sin(a-center),math.cos(a-center)))<half: out.append(v)
        return statistics.median(out) if out else None

def spin(n,sec):
    end=time.time()+sec
    while time.time()<end: rclpy.spin_once(n,timeout_sec=0.05)

rclpy.init(); n=T()
spin(n,3.0)
if n.scan is None: print("  NO SCAN"); sys.exit(1)
print(f"  scan beams={len(n.scan.ranges)} angle_min={n.scan.angle_min:.3f} inc={n.scan.angle_increment:.5f}")
f0,r0=n.sector(0.0),n.sector(math.pi)
print(f"  BEFORE   front={f0}  rear={r0}")
print(f"  commanding linear.x=+{V} m/s for {DUR}s (~{V*DUR*100:.0f} cm)")
t=Twist(); t.linear.x=V
end=time.time()+DUR
while time.time()<end:
    n.pub.publish(t)
    rclpy.spin_once(n,timeout_sec=0.02)
    if n.odom: n.odom_x.append(n.odom.twist.twist.linear.x)
t=Twist()
for _ in range(25):
    n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
spin(n,2.5)
f1,r1=n.sector(0.0),n.sector(math.pi)
print(f"  AFTER    front={f1}  rear={r1}")
print(f"  odom twist.linear.x during move: median={statistics.median(n.odom_x) if n.odom_x else None}")
print()
if f0 and f1:
    d=f1-f0
    print(f"  front delta = {d:+.3f} m  -> {'MOVED FORWARD' if d<-0.02 else ('MOVED BACKWARD' if d>0.02 else 'no clear change')}")
if r0 and r1:
    d=r1-r0
    print(f"  rear  delta = {d:+.3f} m  -> {'MOVED FORWARD' if d>0.02 else ('MOVED BACKWARD' if d<-0.02 else 'no clear change')}")
rclpy.shutdown()
