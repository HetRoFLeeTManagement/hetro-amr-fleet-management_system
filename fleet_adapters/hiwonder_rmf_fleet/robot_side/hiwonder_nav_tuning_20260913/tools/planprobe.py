#!/usr/bin/env python3
"""NO MOTION. Ask planner_server for a path to DX m west of the dock and print it,
then dump local/global costmap cost at the robot cell and along the ray ahead (west)."""
import sys, math, time, rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
NS=sys.argv[1]; DX=float(sys.argv[2]) if len(sys.argv)>2 else 0.4
DOCK={'hiwonder1':(0.0,5.0),'hiwonder2':(0.0,6.0)}[NS]
def yaw_of(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
class P(Node):
    def __init__(s):
        super().__init__('planprobe'); s.lc=None; s.gc=None; s.amcl=None
        q=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        s.create_subscription(OccupancyGrid,f'/{NS}/local_costmap/costmap',lambda m:setattr(s,'lc',m),q)
        s.create_subscription(OccupancyGrid,f'/{NS}/global_costmap/costmap',lambda m:setattr(s,'gc',m),q)
        s.create_subscription(PoseWithCovarianceStamped,f'/{NS}/amcl_pose',lambda m:setattr(s,'amcl',m),q)
        s.ac=ActionClient(s,ComputePathToPose,f'/{NS}/compute_path_to_pose')
def cost(g,x,y):
    if g is None: return None
    i=int((x-g.info.origin.position.x)/g.info.resolution); j=int((y-g.info.origin.position.y)/g.info.resolution)
    if 0<=i<g.info.width and 0<=j<g.info.height: return g.data[j*g.info.width+i]
    return 'out'
rclpy.init(); n=P(); e=time.time()+6
while time.time()<e: rclpy.spin_once(n,timeout_sec=0.1)
a=n.amcl.pose.pose; rx,ry,ryaw=a.position.x,a.position.y,yaw_of(a.orientation)
print(f"  robot (AMCL): ({rx:.2f},{ry:.2f},{math.degrees(ryaw):.0f} deg)")
for name,g in (('local',n.lc),('global',n.gc)):
    if g is None: print(f"  {name} costmap: not received"); continue
    print(f"  {name} costmap frame={g.header.frame_id} res={g.info.resolution} origin=({g.info.origin.position.x:.2f},{g.info.origin.position.y:.2f}) size={g.info.width}x{g.info.height}")
    if name=='local':
        # local costmap is in odom frame; robot is at odom origin-ish -> use TF-free approx: odom(0,0) since launch
        base=(0.0,0.0); hdg=0.0
    else:
        base=(rx,ry); hdg=ryaw
    row=[]
    for d in (0.0,0.1,0.2,0.3,0.4,0.5,0.7,1.0):
        row.append(f"{d:.1f}m:{cost(g,base[0]+d*math.cos(hdg),base[1]+d*math.sin(hdg))}")
    print("   ahead (robot +x):", " ".join(row))
    row=[]
    for d in (-0.5,-0.3,-0.2,0.2,0.3,0.5):
        row.append(f"{d:+.1f}m:{cost(g,base[0]-d*math.sin(hdg),base[1]+d*math.cos(hdg))}")
    print("   sideways (+left):", " ".join(row))
    row=[]
    for d in (0.2,0.3,0.5):
        row.append(f"{d:.1f}m:{cost(g,base[0]-d*math.cos(hdg),base[1]-d*math.sin(hdg))}")
    print("   behind:", " ".join(row))
if not n.ac.wait_for_server(timeout_sec=8): print("  no planner action"); sys.exit(0)
g=ComputePathToPose.Goal(); g.goal.header.frame_id='map'; g.goal.pose.position.x=DOCK[0]-DX; g.goal.pose.position.y=DOCK[1]
g.goal.pose.orientation.z=math.sin(math.pi/2); g.goal.pose.orientation.w=math.cos(math.pi/2); g.use_start=False; g.planner_id='GridBased'
f=n.ac.send_goal_async(g)
while not f.done(): rclpy.spin_once(n,timeout_sec=0.05)
rf=f.result().get_result_async()
while not rf.done(): rclpy.spin_once(n,timeout_sec=0.05)
res=rf.result().result; P_=res.path.poses
print(f"  plan: {len(P_)} poses, frame={res.path.header.frame_id}, planning time {res.planning_time.sec+res.planning_time.nanosec*1e-9:.3f}s")
for i,p in enumerate(P_):
    if i%max(1,len(P_)//8)==0 or i==len(P_)-1:
        print(f"    [{i:2d}] ({p.pose.position.x:.3f},{p.pose.position.y:.3f}) yaw {math.degrees(yaw_of(p.pose.orientation)):.0f}")
rclpy.shutdown()
