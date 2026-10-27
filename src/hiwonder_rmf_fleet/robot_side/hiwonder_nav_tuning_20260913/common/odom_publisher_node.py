#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import os
import math
import time
import rclpy
import signal
import threading
from rclpy.node import Node
from std_srvs.srv import Trigger
from nav_msgs.msg import Odometry
from hiwonder_controller import ackermann, mecanum
from hiwonder_msgs.msg import MotorsState, SetPWMServoState, PWMServoState
from geometry_msgs.msg import Pose2D, Pose, Twist, PoseWithCovarianceStamped, TransformStamped

ODOM_POSE_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                        0, 1e-3, 0, 0, 0, 0,
                        0, 0, 1e6, 0, 0, 0,
                        0, 0, 0, 1e6, 0, 0,
                        0, 0, 0, 0, 1e6, 0,
                        0, 0, 0, 0, 0, 1e-3]))

ODOM_POSE_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                             0, 1e-9, 0, 0, 0, 0,
                             0, 0, 1e6, 0, 0, 0,
                             0, 0, 0, 1e6, 0, 0,
                             0, 0, 0, 0, 1e6, 0,
                             0, 0, 0, 0, 0, 1e-9]))

ODOM_TWIST_COVARIANCE = list(map(float, 
                        [1e-3, 0, 0, 0, 0, 0, 
                         0, 1e-3, 0, 0, 0, 0,
                         0, 0, 1e6, 0, 0, 0,
                         0, 0, 0, 1e6, 0, 0,
                         0, 0, 0, 0, 1e6, 0,
                         0, 0, 0, 0, 0, 1e-3]))

ODOM_TWIST_COVARIANCE_STOP = list(map(float, 
                            [1e-9, 0, 0, 0, 0, 0, 
                              0, 1e-9, 0, 0, 0, 0,
                              0, 0, 1e6, 0, 0, 0,
                              0, 0, 0, 1e6, 0, 0,
                              0, 0, 0, 0, 1e6, 0,
                              0, 0, 0, 0, 0, 1e-9]))

def rpy2qua(roll, pitch, yaw):
    cy = math.cos(yaw*0.5)
    sy = math.sin(yaw*0.5)
    cp = math.cos(pitch*0.5)
    sp = math.sin(pitch*0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    
    q = Pose()
    q.orientation.w = cy * cp * cr + sy * sp * sr
    q.orientation.x = cy * cp * sr - sy * sp * cr
    q.orientation.y = sy * cp * sr + cy * sp * cr
    q.orientation.z = sy * cp * cr - cy * sp * sr
    return q.orientation

def qua2rpy(x, y, z, w):
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - x * z))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (z * z + y * y))
  
    return roll, pitch, yaw

class Controller(Node):
    
    def __init__(self, name):
        rclpy.init()
        super().__init__(name)

        self.x = 0.0
        self.y = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.pose_yaw = 0
        self.last_time = None
        self.current_time = None
        signal.signal(signal.SIGINT, self.shutdown)

        self.ackermann = ackermann.AckermannChassis(wheelbase=0.145, track_width=0.133, wheel_diameter=0.067)
        self.mecanum = mecanum.MecanumChassis(wheelbase=0.1368, track_width=0.1446, wheel_diameter=0.065)
        self.machine_type = os.environ.get('MACHINE_TYPE')

        # Declare parameters
        self.declare_parameter('pub_odom_topic', True)
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('linear_correction_factor', 1.00)
        self.declare_parameter('linear_correction_factor_tank', 0.52)
        self.declare_parameter('angular_correction_factor', 1.00)
        # Per-robot motor polarity for the FORWARD axis (2026-09-13).
        # The vendor hardcoded set_velocity(-self.linear_x, ...). That sign
        # matches hiwonder1's motor wiring but NOT hiwonder2's, where it makes
        # the robot drive backwards on a forward command.
        #
        # This is not merely bad teleop: odometry here is OPEN-LOOP dead
        # reckoning from the COMMAND (cal_odom_fun integrates self.linear_x,
        # there is no encoder feedback), and the negation is applied ONLY to
        # the motor command. So with the wrong polarity the robot physically
        # drives one way while /odom_raw reports the other, and the EKF + AMCL
        # are fed reversed odometry.
        #
        # -1.0 reproduces the original behaviour (hiwonder1).
        #  1.0 is correct for a chassis wired the opposite way (hiwonder2).
        # Set it per robot in hiwonder_controller/config/calibrate_params.yaml.
        self.declare_parameter('linear_x_direction', -1.0)
        # Motor dead-man (2026-09-13). The chassis driver has NO cmd_vel timeout:
        # hiwonder_driver_node zeroes the motors only at startup and shutdown, so
        # if commands stop arriving (Nav2 crash, Wi-Fi drop, adapter death) the
        # wheels hold the LAST speed indefinitely. nav2's velocity_smoother has
        # its own 1 s timeout, but that covers only the controller->smoother
        # link, not smoother->here or teleop->here. 0.0 disables.
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('machine_type', os.environ['MACHINE_TYPE'])
        
        self.pub_odom_topic = self.get_parameter('pub_odom_topic').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        
        #self.machine_type = os.environ.get('MACHINE_TYPE', 'MentorPi_Mecanum')
        

        self.linear_factor = self.get_parameter('linear_correction_factor').value
        self.angular_factor = self.get_parameter('angular_correction_factor').value
        self.linear_x_direction = float(
            self.get_parameter('linear_x_direction').value)
        self.cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self.last_cmd_time = None
        self._timed_out = False

        self.clock = self.get_clock() 
        if self.pub_odom_topic:
            self.odom = Odometry()
            self.odom.header.frame_id = self.odom_frame_id
            self.odom.child_frame_id = self.base_frame_id
            
            self.odom.pose.covariance = ODOM_POSE_COVARIANCE
            self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
            
            self.odom_pub = self.create_publisher(Odometry, 'odom_raw', 1)
            self.dt = 1.0/50.0

            threading.Thread(target=self.cal_odom_fun, daemon=True).start()
        self.get_logger().info('\033[1;32m%f %f\033[0m' % (self.linear_factor, self.angular_factor))
        self.motor_pub = self.create_publisher(MotorsState, 'set_motor', 1)
#         self.servo_state_pub = self.create_publisher(SetPWMServoState, 'hiwonder_driver/pwm_servo/set_state', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'set_pose', 1)
        self.create_subscription(Pose2D, 'set_odom', self.set_odom, 1)
#         self.create_subscription(Twist, 'hiwonder_controller/cmd_vel', self.cmd_vel_callback, 1)
#         self.create_subscription(Twist, '/app/cmd_vel', self.acker_cmd_vel_callback, 1)
        self.create_subscription(Twist, 'cmd_vel', self.app_cmd_vel_callback, 1)
        self.create_service(Trigger, 'hiwonder_controller/load_calibrate_param', self.load_calibrate_param)
        self.create_service(Trigger, '~/init_finish', self.get_node_state)
        self.get_logger().info('\033[1;32m%s\033[0m' % 'start')

    def get_node_state(self, request, response):
        response.success = True
        return response

    def shutdown(self, signum, frame):
        self.get_logger().info('\033[1;32m%s\033[0m' % 'shutdown')
        rclpy.shutdown()

    def load_calibrate_param(self, request, response):
        if self.machine_type == 'JetRover_Tank':
            self.linear_factor = self.get_parameter('~linear_correction_factor_tank').value or 0.52
        else:
            self.linear_factor = self.get_parameter('~linear_correction_factor').value or 1.00
        self.angular_factor = self.get_parameter('~angular_correction_factor').value or 1.00
        self.get_logger().info('\033[1;32m%s\033[0m' % 'load_calibrate_param')

        response.success = True
        return response

    def set_odom(self, msg):
        self.odom = Odometry()
        self.odom.header.frame_id = self.odom_frame_id
        self.odom.child_frame_id = self.base_frame_id
        
        self.odom.pose.covariance = ODOM_POSE_COVARIANCE
        self.odom.twist.covariance = ODOM_TWIST_COVARIANCE
        self.odom.pose.pose.position.x = msg.x
        self.odom.pose.pose.position.y = msg.y
        self.pose_yaw = msg.theta
        self.odom.pose.pose.orientation = rpy2qua(0, 0, self.pose_yaw)
        
        self.linear_x = 0
        self.linear_y = 0
        self.angular_z = 0
        
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = self.odom_frame_id
        pose.header.stamp = self.clock().now().to_msg()
        pose.pose.pose = self.odom.pose.pose
        pose.pose.covariance = ODOM_POSE_COVARIANCE
        self.pose_pub.publish(pose)

    def app_cmd_vel_callback(self, msg):
        if msg.linear.x > 0.2:
            msg.linear.x = 0.2
        if msg.linear.x < -0.2:
            msg.linear.x = -0.2
        if msg.linear.y > 0.2:
            msg.linear.y = 0.2
        if msg.linear.y < -0.2:
            msg.linear.y = -0.2
        if msg.angular.z > 0.5:
            msg.angular.z = 0.5
        if msg.angular.z < -0.5:
            msg.angular.z = -0.5
        self.cmd_vel_callback(msg)
    
    def acker_cmd_vel_callback(self, msg):
        if msg.linear.x == 0:
            msg.linear.z = 1.0
            servo_state = PWMServoState()
            servo_state.id = [3]
            servo_state.position = [1500 + int(math.degrees(msg.angular.z)/180*2000)]
            data = SetPWMServoState()
            data.state = [servo_state]
            data.duration = 0.02
#             self.servo_state_pub.publish(data)
        else:
            if msg.angular.z != 0:
                r = 0.145/math.tan(msg.angular.z)
                msg.angular.z = msg.linear.x / r
        self.cmd_vel_callback(msg)

    def cmd_vel_callback(self, msg):
        self.last_cmd_time = time.time()
        self._timed_out = False
        if self.machine_type == 'MentorPi_Mecanum':
            self.linear_x = msg.linear.x
            self.linear_y = msg.linear.y
            self.angular_z = msg.angular.z
            speeds = self.mecanum.set_velocity(
                self.linear_x_direction * self.linear_x,
                self.linear_y, self.angular_z)
            self.motor_pub.publish(speeds)
            
        elif self.machine_type == 'MentorPi_Acker':
            self.linear_x = msg.linear.x
            if msg.angular.z != 0:
                r = self.linear_x / msg.angular.z
                if r == 0:
                    self.angular_z = 0.0
                else:
                    self.angular_z = msg.angular.z
            else:
                self.angular_z = 0.0
            speeds = self.ackermann.set_velocity(self.linear_x, self.angular_z)
            
            self.motor_pub.publish(speeds[1])
            if speeds[0] is not None:
                servo_state = PWMServoState()
                servo_state.id = [3]
                servo_state.position = [int(speeds[0])]
                data = SetPWMServoState()
                data.state = [servo_state]
                data.duration = 0.02
#                 self.servo_state_pub.publish(data)

        # elif self.machine_type == 'MentorPi_Acker':
        #     self.linear_x = msg.linear.x

        #     if msg.angular.z != 0:
        #         r = self.linear_x / msg.angular.z
        #         if r == 0:
        #             self.angular_z = 0.0
        #         else:
        #             self.angular_z = msg.angular.z
        #         servo_state = PWMServoState()
        #         servo_state.id = [3]
        #         speeds = self.ackermann.set_velocity(self.linear_x, self.angular_z)
        #         self.motor_pub.publish(speeds[1])
                
        #         if speeds[0] is not None:
        #             servo_state.position = [int(speeds[0])]
        #             data = SetPWMServoState()
        #             data.state = [servo_state]
        #             data.duration = 0.02
#         #             self.servo_state_pub.publish(data)
        #     else:
        #         self.angular_z = 0.0
        #         speeds = self.ackermann.set_velocity(self.linear_x, self.angular_z)
        #         self.motor_pub.publish(speeds[1])

    def _enforce_cmd_timeout(self):
        if self.cmd_vel_timeout <= 0.0 or self.last_cmd_time is None or self._timed_out:
            return
        if time.time() - self.last_cmd_time > self.cmd_vel_timeout:
            moving = (self.linear_x != 0 or self.linear_y != 0 or self.angular_z != 0)
            self.linear_x = 0.0
            self.linear_y = 0.0
            self.angular_z = 0.0
            if moving:
                if self.machine_type == 'MentorPi_Mecanum':
                    self.motor_pub.publish(self.mecanum.set_velocity(0.0, 0.0, 0.0))
                self.get_logger().warn(
                    f'no cmd_vel for {self.cmd_vel_timeout:.1f}s while moving - motors zeroed')
            self._timed_out = True

    def cal_odom_fun(self):
        while True:
            self._enforce_cmd_timeout()
            self.current_time = time.time()
            if self.last_time is None:
                self.dt = 0.0
            else:
                self.dt = self.current_time - self.last_time

            self.odom.header.stamp = self.clock.now().to_msg()
            
            # 2026-09-13: integrate the SIDEWAYS component too.
            # The vendor wrote differential-drive odometry for a MECANUM
            # chassis: both deltas used linear_x and self.linear_y was never
            # used, so a strafe was invisible to odometry. Measured effect -
            # a 26 cm strafe left AMCL at 52.5% scan match with cov[0]=0.79
            # (above the RMF adapter's 0.5 gate), because the laser saw the
            # world move while odom reported standing still.
            #
            # This is the body->world rotation of the velocity vector. With
            # linear_y == 0 it reduces EXACTLY to the previous two lines, so
            # differential use (and the Ackermann path, which never assigns
            # linear_y) is unaffected.
            delta_x = (self.linear_x * math.cos(self.pose_yaw)
                       - self.linear_y * math.sin(self.pose_yaw)) * self.dt
            delta_y = (self.linear_x * math.sin(self.pose_yaw)
                       + self.linear_y * math.cos(self.pose_yaw)) * self.dt
            delta_yaw = self.angular_z * self.angular_factor * self.dt

            self.x += delta_x
            self.y += delta_y
            self.pose_yaw += delta_yaw

            self.odom.pose.pose.position.x = self.linear_factor * self.x
            self.odom.pose.pose.position.y = self.linear_factor * self.y
            self.odom.pose.pose.orientation = rpy2qua(0.0, 0.0, self.pose_yaw)
            self.odom.twist.twist.linear.x = self.linear_x
            self.odom.twist.twist.linear.y = self.linear_y
            self.odom.twist.twist.angular.z = self.angular_z * self.angular_factor

            if self.linear_x == 0 and self.linear_y == 0 and self.angular_z == 0:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE_STOP
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE_STOP
            else:
                self.odom.pose.covariance = ODOM_POSE_COVARIANCE
                self.odom.twist.covariance = ODOM_TWIST_COVARIANCE

            self.odom_pub.publish(self.odom)
            self.last_time = self.current_time
            time.sleep(0.02)


def main():
    node = Controller('odom_publisher')
# <<<<<<< HEAD
    rclpy.spin(node)  # 循环等待ROS2退出(loop waiting for ROS2 to exit)
# =======
    rclpy.spin(node)  
# >>>>>>> main
if __name__ == "__main__":
    main()

