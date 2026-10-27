# Forward/backward polarity fix (2026-09-13)

## Symptom
On **hiwonder2**, a forward command drove the robot backward and vice versa.
hiwonder1 was unaffected.

## Root cause
`odom_publisher_node.py` hardcoded the motor command sign:

    speeds = self.mecanum.set_velocity(-self.linear_x, self.linear_y, self.angular_z)

That `-` matches hiwonder1's motor wiring but not hiwonder2's. Both robots run
a byte-identical image (hiwonder2 was cloned from hiwonder1), so the hardcoded
sign could not be right for both.

## Why it mattered more than teleop
Odometry on this platform is **open-loop dead reckoning from the COMMAND** -
there is no encoder feedback:

    cal_odom_fun():  delta_x = self.linear_x * dt * cos(pose_yaw)
                     odom.twist.twist.linear.x = self.linear_x

and the negation was applied **only to the motor command**. So with the wrong
polarity the robot physically drove one way while `/odom_raw` reported the
other, feeding the EKF and AMCL exactly reversed odometry. Navigation would
diverge, not merely feel backwards.

## Fix
The sign is now a per-robot parameter, read from
`hiwonder_controller/config/calibrate_params.yaml` (already the per-robot
calibration file), so both robots keep running one identical image:

    self.declare_parameter('linear_x_direction', -1.0)   # vendor default
    speeds = self.mecanum.set_velocity(
        self.linear_x_direction * self.linear_x, self.linear_y, self.angular_z)

    hiwonder1: linear_x_direction = -1.0   (unchanged behaviour)
    hiwonder2: linear_x_direction =  1.0

Only the x axis is touched; strafe (y) and rotation (z) are untouched.

## Applied
- hiwonder2: DONE, rebuilt, `ros2 param get` confirms 1.0. NOT yet driven.
- hiwonder1: NOT applied (robot powered off). It still has the hardcoded `-`,
  which is behaviourally identical to the -1.0 default, so it is safe. Deploy
  `odom_publisher_node.py` + `calibrate_params.hiwonder1.yaml` when convenient
  so both robots run the same code.

## Still to verify
Drive hiwonder2 forward and confirm it moves forward AND `/hiwonder2/odom_raw`
twist.linear.x is positive at the same time. If it is still reversed, the
chassis may differ in more than polarity (check MACHINE_TYPE is really
MentorPi_Mecanum for this unit).
