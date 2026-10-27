#!/usr/bin/env python3
"""MPPI critic bisection with ~0.6 s probes. Goal = 0.3 m straight ahead of the current AMCL pose.
Each probe: set params, send goal, capture the first cmd_vel_nav outputs + MPPI's transformed plan,
cancel, zero cmd_vel. Guard: cancel if odom heading changes > 12 deg. Restores params at the end."""
import sys, time, math, subprocess, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
NS=sys.argv[1]; CS=f'/{NS}/controller_server'
def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(a): return (a+math.pi)%(2*math.pi)-math.pi
def pset(name,val):
    r=subprocess.run(['ros2','param','set',CS,f'FollowPath.{name}',str(val)],capture_output=True,text=True,timeout=15)
    ok='successful' in r.stdout.lower(); 
    if not ok: print(f"      param {name}={val}: {r.stdout.strip()} {r.stderr.strip()[:80]}")
    return ok
class B(Node):
    def __init__(s):
        super().__init__('mppi_bisect'); s.odom=None; s.amcl=None; s.cmds=[]; s.tplan=None; s.plan=None
        s.ac=ActionClient(s,NavigateToPose,f'/{NS}/navigate_to_pose')
        s.create_subscription(Twist,f'/{NS}/cmd_vel_nav',lambda m:s.cmds.append((m.linear.x,m.linear.y,m.angular.z)),10)
        s.create_subscription(Odometry,f'/{NS}/odom',lambda m:setattr(s,'odom',m),10)
        s.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',lambda m:setattr(s,'amcl',m),
            QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        s.create_subscription(Path,f'/{NS}/transformed_global_plan',lambda m:setattr(s,'tplan',m),10)
        s.create_subscription(Path,f'/{NS}/plan',lambda m:setattr(s,'plan',m),10)
        s.zero=s.create_publisher(Twist,f'/{NS}/cmd_vel',10)
    def halt(s):
        for _ in range(8): s.zero.publish(Twist()); rclpy.spin_once(s,timeout_sec=0.02)
def spin(n,t):
    e=time.time()+t
    while time.time()<e: rclpy.spin_once(n,timeout_sec=0.02)
def probe(n,label):
    n.cmds=[]; n.tplan=None; n.plan=None
    a=n.amcl.pose.pose; ay=yaw_of(a.orientation)
    g=NavigateToPose.Goal(); g.pose.header.frame_id='map'; g.pose.header.stamp=n.get_clock().now().to_msg()
    g.pose.pose.position.x=a.position.x+0.3*math.cos(ay); g.pose.pose.position.y=a.position.y+0.3*math.sin(ay)
    g.pose.pose.orientation.z=math.sin(ay/2); g.pose.pose.orientation.w=math.cos(ay/2)
    o0=yaw_of(n.odom.pose.pose.orientation); t0=time.time()
    f=n.ac.send_goal_async(g)
    while not f.done(): rclpy.spin_once(n,timeout_sec=0.02)
    gh=f.result()
    if not gh.accepted: print(f"  {label}: goal rejected"); return
    reason=''
    while time.time()-t0<1.2 and len(n.cmds)<6:
        rclpy.spin_once(n,timeout_sec=0.02)
        d=math.degrees(wrap(yaw_of(n.odom.pose.pose.orientation)-o0))
        if abs(d)>12: reason=f' GUARD dyaw {d:+.0f}'; break
    gh.cancel_goal_async(); spin(n,0.4); n.halt(); spin(n,0.8)
    c=' '.join(f"({vx:+.2f},{wz:+.2f})" for vx,_,wz in n.cmds[:5])
    ry=yaw_of(n.odom.pose.pose.orientation)
    tp=''
    if n.tplan and n.tplan.poses:
        p0=n.tplan.poses[0].pose; pl=n.tplan.poses[-1].pose
        tp=f" | tplan[{n.tplan.header.frame_id}] {len(n.tplan.poses)}p first({p0.position.x:.2f},{p0.position.y:.2f},{math.degrees(yaw_of(p0.orientation)):.0f}) last({pl.position.x:.2f},{pl.position.y:.2f},{math.degrees(yaw_of(pl.orientation)):.0f}) robot_odom({n.odom.pose.pose.position.x:.2f},{n.odom.pose.pose.position.y:.2f},{math.degrees(ry):.0f})"
    print(f"  {label:34s}: cmd(vx,wz) {c}{reason}{tp}")
rclpy.init(); n=B()
if not n.ac.wait_for_server(timeout_sec=10): print("no action server"); sys.exit(1)
spin(n,2)
print(f"  start AMCL ({n.amcl.pose.pose.position.x:.2f},{n.amcl.pose.pose.position.y:.2f},{math.degrees(yaw_of(n.amcl.pose.pose.orientation)):.0f} deg)")
base={'vx_max':0.1,'wz_max':0.3,'visualize':True}
for k,v in base.items(): pset(k,v)
spin(n,1.0)
CRITICS=['GoalAngleCritic','PathAngleCritic','PathFollowCritic','PathAlignCritic','PreferForwardCritic','CostCritic','ConstraintCritic','GoalCritic']
try:
    probe(n,'V0 baseline (vx.1 wz.3)')
    for c in CRITICS:
        if pset(f'{c}.enabled',False):
            spin(n,0.8); probe(n,f'V- {c} OFF'); pset(f'{c}.enabled',True); spin(n,0.5)
    if pset('motion_model','DiffDrive'):
        spin(n,1.0); probe(n,'V8 motion_model=DiffDrive'); pset('motion_model','Omni')
finally:
    n.halt()
    for k,v in {'vx_max':0.30,'wz_max':0.8,'visualize':False}.items(): pset(k,v)
    for c in CRITICS: pset(f'{c}.enabled',True)
    print("  params restored; final AMCL", f"({n.amcl.pose.pose.position.x:.2f},{n.amcl.pose.pose.position.y:.2f},{math.degrees(yaw_of(n.amcl.pose.pose.orientation)):.0f})")
rclpy.shutdown()
