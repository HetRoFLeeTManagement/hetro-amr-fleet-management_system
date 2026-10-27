#!/usr/bin/env python3
"""Strafe-direction test. vy=+0.1 is LEFT in ROS. Moving left must make the
LEFT sector range shrink and the RIGHT sector grow."""
import math, time, statistics, sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
NS='hiwonder2'; VY=0.10; DUR=2.5
class T(Node):
    def __init__(self):
        super().__init__('strafetest'); self.scan=None
        self.create_subscription(LaserScan,f'/{NS}/scan',lambda m:setattr(self,'scan',m),
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.pub=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)
    def sec(self,c,half=0.20):
        s=self.scan; out=[]
        for i,v in enumerate(s.ranges):
            if not(s.range_min<v<s.range_max) or math.isinf(v) or math.isnan(v): continue
            a=s.angle_min+i*s.angle_increment
            if abs(math.atan2(math.sin(a-c),math.cos(a-c)))<half: out.append(v)
        return statistics.median(out) if out else None
def spin(n,s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)
rclpy.init(); n=T(); spin(n,3.0)
if n.scan is None: print("  NO SCAN"); sys.exit(1)
L0,R0=n.sec(math.pi/2),n.sec(3*math.pi/2)
print(f"  BEFORE  left={L0}  right={R0}")
if L0 is None or R0 is None: print("  need both walls visible"); sys.exit(1)
if min(L0,R0) < 0.35: print(f"  ABORT: only {min(L0,R0):.2f} m clearance"); sys.exit(1)
print(f"  commanding vy=+{VY} (LEFT) for {DUR}s  (~{VY*DUR*100:.0f} cm)")
t=Twist(); t.linear.y=VY; e=time.time()+DUR
while time.time()<e: n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
t=Twist()
for _ in range(25): n.pub.publish(t); rclpy.spin_once(n,timeout_sec=0.02)
spin(n,2.5)
L1,R1=n.sec(math.pi/2),n.sec(3*math.pi/2)
print(f"  AFTER   left={L1}  right={R1}")
dL,dR=L1-L0,R1-R0
print(f"  left delta {dL:+.3f}   right delta {dR:+.3f}")
print()
if abs(dL)<0.03 and abs(dR)<0.03: print("  INCONCLUSIVE - barely moved (mecanum strafe may be weak)")
elif dL<0 and dR>0: print("  => moved LEFT. Strafe CORRECT.")
elif dL>0 and dR<0: print("  => moved RIGHT. STRAFE IS INVERTED.")
else: print("  => ambiguous (walls may not be parallel)")
rclpy.shutdown()
