#!/usr/bin/env python

import rospy
import tf
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from mav_msgs.msg import RateThrust  # <-- IMPORT THE CORRECT MESSAGE TYPE

import math

class PIDController:
    """
    A simple PID controller class.
    """
    def __init__(self, kp, ki, kd, integral_limit, output_limit, dt):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self.dt = dt
        self.integral = 0.0
        self.prev_error = 0.0

    def compute(self, desired, measured):
        error = desired - measured
        self.integral += error * self.dt
        self.integral = max(min(self.integral, self.integral_limit), -self.integral_limit)
        derivative = (error - self.prev_error) / self.dt
        self.prev_error = error
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        if self.output_limit != 0.0:
            output = max(min(output, self.output_limit), -self.output_limit)
        return output

class MidLevelControllerNode:
    def __init__(self):
        rospy.init_node('mid_level_attitude_controller')
        self.rate = 500.0  # Control loop frequency
        self.dt = 1.0 / self.rate

        # --- PID CONTROLLERS FOR ATTITUDE (Outer Loop) ---
        # These controllers take a desired angle and output a desired RATE to achieve it.
        # Gains are from the platform_defaults_cf2.h file you provided.
        self.pid_roll = PIDController(kp=6.0, ki=3.0, kd=0.0, integral_limit=20.0, output_limit=300.0, dt=self.dt)
        self.pid_pitch = PIDController(kp=6.0, ki=3.0, kd=0.0, integral_limit=20.0, output_limit=300.0, dt=self.dt)
        
        # Current and desired state variables
        self.current_roll = 0.0
        self.current_pitch = 0.0
        self.desired_roll = 1
        self.desired_pitch = 1
        self.desired_yaw_rate = 0.0
        self.desired_thrust = 0.0
        self.imu_received = False
        self.setpoint_received = False

        # --- SUBSCRIBERS AND PUBLISHERS ---
        # Subscribe to the IMU topic that IS being published
        rospy.Subscriber('/crazyflie2/imu', Imu, self.imu_callback)
        # Subscribe to the same setpoint topic as before
        rospy.Subscriber('/setpoint', Twist, self.setpoint_callback)
        # Publish to the RATE controller topic
        self.rate_thrust_pub = rospy.Publisher('/crazyflie2/command/rate_thrust', RateThrust, queue_size=10)

        # Start the main control loop
        rospy.Timer(rospy.Duration(self.dt), self.control_loop)
        rospy.loginfo("Mid-level attitude controller initialized.")
        rospy.loginfo("Subscribing to /crazyflie2/imu for feedback.")
        rospy.loginfo("Publishing to /crazyflie2/command/rate_thrust.")

    def imu_callback(self, msg):
        quaternion = (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
        euler = tf.transformations.euler_from_quaternion(quaternion)
        self.current_roll = euler[0]  # Output is in radians
        self.current_pitch = euler[1] # Output is in radians
        self.imu_received = True

    def setpoint_callback(self, msg):
        # Setpoint angles are in DEGREES, convert to RADIANS for calculations
        self.desired_roll = math.radians(msg.angular.x)
        self.desired_pitch = math.radians(msg.angular.y)
        # Yaw rate is a pass-through value
        self.desired_yaw_rate = math.radians(msg.angular.z)
        # Thrust is a 0-65535 value
        self.desired_thrust = msg.linear.z
        self.setpoint_received = True

    def control_loop(self, event):
        if not self.imu_received or not self.setpoint_received:
            # Wait for first messages to arrive
            return

        # --- Run PID Controllers ---
        # Calculate the required roll RATE to achieve the desired roll ANGLE
        roll_rate_cmd = self.pid_roll.compute(self.desired_roll, self.current_roll)
        # Calculate the required pitch RATE to achieve the desired pitch ANGLE
        pitch_rate_cmd = self.pid_pitch.compute(self.desired_pitch, self.current_pitch)
        
        # --- Normalize Thrust ---
        # Convert the 0-65535 thrust command to a 0.0-1.0 normalized value
        normalized_thrust = self.desired_thrust / 65535.0
        
        # --- Create and Publish Command ---
        rate_thrust_msg = RateThrust()
        rate_thrust_msg.header.stamp = rospy.Time.now()
        
        # Populate the angular_rates field (in rad/s)
        rate_thrust_msg.angular_rates.x = roll_rate_cmd
        rate_thrust_msg.angular_rates.y = pitch_rate_cmd
        rate_thrust_msg.angular_rates.z = self.desired_yaw_rate
        
        # Populate the thrust field (normalized 0.0-1.0)
        rate_thrust_msg.thrust.z = normalized_thrust
        rospy.loginfo_throttle(1, f"Publishing RateThrust: roll_rate={roll_rate_cmd:.2f}, pitch_rate={pitch_rate_cmd:.2f}, yaw_rate={self.desired_yaw_rate:.2f}, thrust={normalized_thrust:.2f}")
        self.rate_thrust_pub.publish(rate_thrust_msg)

if __name__ == '__main__':
    try:
        controller_node = MidLevelControllerNode()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
