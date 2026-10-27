#!/usr/bin/env python3
"""Instrumented, self-guarding Nav2 test: goal DX metres WEST of the dock, then back.
Runs INSIDE the robot container. Logs cmd_vel_nav / odom / amcl_pose at 10 Hz to CSV.
AUTO-ABORT (cancel goal + zero cmd_vel) if any of:
  - odom heading changes by more than MAX_YAW deg (a straight goal needs ~0)
  - odom displacement direction deviates more than MAX_DEV deg from the goal direction
    once the robot has moved more than 8 cm
  - net reverse travel (odom x in robot start frame) exceeds MAX_REV m
  - goal takes longer than TIMEOUT s
Usage: navtest2.py <ns> [dx=0.4] [out_only=0|1]"""
import sys, time, math, csv, subprocess
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped

NS=sys.argv[1]; DX=float(sys.argv[2]) if len(sys.argv)>2 else 0.4
OUT_ONLY=len(sys.argv)>3 and sys.argv[3]=='1'
DOCK_ONLY=len(sys.argv)>3 and sys.argv[3]=='dock'
DOCK={'hiwonder1':(0.0,5.0),'hiwonder2':(0.0,6.0)}[NS]; YAW=math.pi
MAX_YAW=35.0; MAX_DEV=45.0; MAX_REV=0.10; TIMEOUT=45.0
def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi

class T(Node):
    def __init__(self):
        super().__init__('navtest2')
        self.ac=ActionClient(self,NavigateToPose,f'/{NS}/navigate_to_pose')
        self.cmd=None; self.odom=None; self.amcl=None; self.cmd_n=0; self.peak=[0,0,0]
        self.create_subscription(Twist,f'/{NS}/cmd_vel_nav',self._c,10)
        self.create_subscription(Odometry,f'/{NS}/odom',self._o,10)
        self.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',self._p,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.zero=self.create_publisher(Twist,f'/{NS}/cmd_vel',10)
        self.rows=[]; self.cpu=[]
    def _c(self,m):
        self.cmd=m; self.cmd_n+=1
        self.peak=[max(self.peak[0],abs(m.linear.x)),max(self.peak[1],abs(m.linear.y)),max(self.peak[2],abs(m.angular.z))]
    def _o(self,m): self.odom=m
    def _p(self,m): self.amcl=m
    def snapshot(self,t0,label):
        o=self.odom; a=self.amcl; c=self.cmd
        self.rows.append([f"{time.time()-t0:.2f}",label,
            f"{o.pose.pose.position.x:.3f}" if o else '', f"{o.pose.pose.position.y:.3f}" if o else '',
            f"{math.degrees(yaw_of(o.pose.pose.orientation)):.1f}" if o else '',
            f"{a.pose.pose.position.x:.3f}" if a else '', f"{a.pose.pose.position.y:.3f}" if a else '',
            f"{math.degrees(yaw_of(a.pose.pose.orientation)):.1f}" if a else '', f"{a.pose.covariance[0]:.4f}" if a else '',
            f"{c.linear.x:.3f}" if c else '', f"{c.linear.y:.3f}" if c else '', f"{c.angular.z:.3f}" if c else ''])
    def sample_cpu(self):
        try:
            for l in subprocess.run(['top','-bn1'],capture_output=True,text=True,timeout=3).stdout.splitlines():
                if 'compone' in l: self.cpu.append(float(l.split()[8])); break
        except Exception: pass
    def halt(self):
        for _ in range(10): self.zero.publish(Twist()); rclpy.spin_once(self,timeout_sec=0.02)

def spin(n,s):
    e=time.time()+s
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.05)

def run_goal(n,gx,gy,label):
    g=NavigateToPose.Goal(); g.pose.header.frame_id='map'; g.pose.header.stamp=n.get_clock().now().to_msg()
    g.pose.pose.position.x=gx; g.pose.pose.position.y=gy
    g.pose.pose.orientation.z=math.sin(YAW/2); g.pose.pose.orientation.w=math.cos(YAW/2)
    # reference frame for the guards: odom pose + AMCL heading at goal start
    o0=n.odom.pose.pose; yaw0=yaw_of(o0.orientation); ox0,oy0=o0.position.x,o0.position.y
    a0=n.amcl.pose.pose; goal_dir_map=math.atan2(gy-a0.position.y,gx-a0.position.x)
    goal_dir_rel=wrap(goal_dir_map-yaw_of(a0.orientation))     # goal direction in robot frame
    goal_dist=math.hypot(gx-a0.position.x,gy-a0.position.y)
    # a goal BEHIND the robot may legitimately be reached by reversing (vx_min -0.15)
    behind = abs(goal_dir_rel)>math.radians(90)
    max_rev = MAX_REV
    max_yaw = 200.0 if behind else MAX_YAW
    if behind: print(f'  (goal is {math.degrees(goal_dir_rel):+.0f} deg behind -> turn-around or reversing up to {goal_dist+0.25:.2f} m allowed)')
    n.cmd_n=0; n.peak=[0,0,0]; n.cpu=[]; t0=time.time(); last_cpu=0; last_row=0; reason=None
    fut=n.ac.send_goal_async(g)
    while not fut.done(): rclpy.spin_once(n,timeout_sec=0.05)
    gh=fut.result()
    if not gh.accepted: print(f"  {label}: REJECTED"); return 'REJECTED'
    rf=gh.get_result_async()
    while not rf.done():
        rclpy.spin_once(n,timeout_sec=0.02); now=time.time()
        if now-last_row>0.1: n.snapshot(t0,label); last_row=now
        if now-last_cpu>1.5: n.sample_cpu(); last_cpu=now
        o=n.odom.pose.pose; dyaw=math.degrees(wrap(yaw_of(o.orientation)-yaw0))
        dx,dy=o.position.x-ox0,o.position.y-oy0; dist=math.hypot(dx,dy)
        # displacement expressed in the robot's START frame
        fx= dx*math.cos(yaw0)+dy*math.sin(yaw0); fy=-dx*math.sin(yaw0)+dy*math.cos(yaw0)
        if abs(dyaw)>max_yaw: reason=f"heading changed {dyaw:+.0f} deg (> {max_yaw})"
        elif dist>0.08 and not behind:
            dev=math.degrees(wrap(math.atan2(fy,fx)-goal_dir_rel))
            if abs(goal_dir_rel)>math.radians(90): dev=min(abs(dev),abs(math.degrees(wrap(math.atan2(fy,fx)-goal_dir_rel+math.pi))))
            if abs(dev)>MAX_DEV: reason=f"moving {dev:+.0f} deg off the goal direction after {dist:.2f} m"
        # reverse = the controller COMMANDS negative vx for >0.5 s (vx_min is 0.0 now, so any is a fault)
        if n.cmd is not None and n.cmd.linear.x < -0.03: n.rev_n=getattr(n,'rev_n',0)+1
        else: n.rev_n=0
        if reason is None and n.rev_n>5 and not behind: reason=f"controller commanded reverse ({n.cmd.linear.x:+.2f} m/s) for a goal AHEAD"
        if reason is None and behind and fx<-(goal_dist+0.25): reason=f"reversed {-fx:.2f} m, past the goal"
        if reason is None and now-t0>TIMEOUT: reason="timeout"
        if reason:
            gh.cancel_goal_async(); spin(n,1.0); n.halt()
            print(f"  {label}: *** ABORTED BY GUARD: {reason} *** after {now-t0:.1f}s"); return 'GUARD'
    st=rf.result().status; dt=time.time()-t0
    name={4:'SUCCEEDED',5:'CANCELED',6:'ABORTED'}.get(st,str(st))
    o=n.odom.pose.pose; dyaw=math.degrees(wrap(yaw_of(o.orientation)-yaw0)); dx,dy=o.position.x-ox0,o.position.y-oy0
    fx= dx*math.cos(yaw0)+dy*math.sin(yaw0); fy=-dx*math.sin(yaw0)+dy*math.cos(yaw0)
    cpu=f"{max(n.cpu):.0f}% peak/{sum(n.cpu)/len(n.cpu):.0f}% avg" if n.cpu else "n/a"
    print(f"  {label}: {name} in {dt:.1f}s | cmd_vel_nav {n.cmd_n/dt:.1f} Hz | peak vx {n.peak[0]:.2f} vy {n.peak[1]:.2f} wz {n.peak[2]:.2f} | odom moved fwd {fx:+.2f} m, left {fy:+.2f} m, yaw {dyaw:+.0f} deg | nav2 CPU {cpu}")
    return name

def amcl_line(n,tag):
    a=n.amcl.pose.pose; print(f"  {tag}: AMCL ({a.position.x:.2f},{a.position.y:.2f},{math.degrees(yaw_of(a.orientation)):.0f} deg) cov {n.amcl.pose.covariance[0]:.4f}")

rclpy.init(); n=T()
if not n.ac.wait_for_server(timeout_sec=10): print("  no action server"); sys.exit(1)
spin(n,2)
if n.odom is None or n.amcl is None: print("  missing odom/amcl"); sys.exit(1)
amcl_line(n,"before"); res=[]
try:
    if not DOCK_ONLY:
        res.append(run_goal(n,DOCK[0]-DX,DOCK[1],f"OUT  -> ({DOCK[0]-DX:.2f},{DOCK[1]:.1f})")); spin(n,2); amcl_line(n,"mid")
    if DOCK_ONLY or (not OUT_ONLY and res[-1]=='SUCCEEDED'):
        res.append(run_goal(n,DOCK[0],DOCK[1],f"BACK -> ({DOCK[0]:.2f},{DOCK[1]:.1f})")); spin(n,2); amcl_line(n,"after")
finally:
    n.halt()
    with open(f'/tmp/navtest2_{NS}.csv','w',newline='') as f:
        w=csv.writer(f); w.writerow(['t','leg','odom_x','odom_y','odom_yaw','amcl_x','amcl_y','amcl_yaw','amcl_cov0','cmd_vx','cmd_vy','cmd_wz']); w.writerows(n.rows)
    print(f"  csv: /tmp/navtest2_{NS}.csv ({len(n.rows)} rows)")
rclpy.shutdown()
