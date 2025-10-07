#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry 
# IMPORTANT: Import the correct message type for the output
from mav_msgs.msg import RollPitchYawrateThrustCrazyflie 
from crazyflie_ros.controllers import PIDController, YawPIDController
import numpy as np

from scipy.spatial.transform import Rotation as R
from tf.transformations import euler_from_quaternion
import math

class Controller_caspid:
    def __init__(self, drone_id='crazyflie2'): # Using your simulator's drone name
        rospy.init_node('caspid_node', anonymous=True)
        
        # Subscribers (Updated to match your simulator topics)
        rospy.Subscriber('/' + drone_id + '/odometry', Odometry, self.pose_callback)
        rospy.Subscriber('/' + drone_id + '/setpoint', PoseStamped, self.setpoint_callback)
        
        # --- MODIFICATION 1: Change the Publisher ---
        # Publish the message type the simulator's controller node is expecting
        self.cmd_pub = rospy.Publisher('/' + drone_id + '/command/roll_pitch_yawrate_thrust', RollPitchYawrateThrustCrazyflie, queue_size=10)
        


        self.HOVER_THRUST_CF = 5000
        self.K_THRUST = 0.000081
        self.DRONE_MASS_KG = 0.027  # kg
        self.GRAVITY = 9.81  # m/s²
        self.MAX_ANGLE_DEG = 30  # degrees
        self.MAX_YAW_RATE_DEG = 200 
        # --- RESTORED: Using your original PID parameter loading logic ---com
        # Outer Loop (Position) PID Gains
        kp_xy_pos =  2.3
        ki_xy_pos = 0.0
        kd_xy_pos = 2.0
        kp_z_pos = 10.0
        ki_z_pos = 0.5
        kd_z_pos =  5.0

        # Inner Loop (Velocity) PID Gains
        kp_xy_vel =  0.8
        ki_xy_vel = 0.1
        kd_xy_vel =  0.4
        kp_z_vel =  5.0
        ki_z_vel =  0.1
        kd_z_vel =  0.2
        
        # Yaw Controller Gains
        kp_yaw =  0.5
        ki_yaw =  0.0
        kd_yaw =  0.1

        # Initialize PID controllers with your parameters
        self.pid_px = PIDController(kp=kp_xy_pos, ki=ki_xy_pos, kd=kd_xy_pos,setpoint=0)
        self.pid_py = PIDController(kp=kp_xy_pos, ki=ki_xy_pos, kd=kd_xy_pos,setpoint=0)
        self.pid_pz = PIDController(kp=kp_z_pos, ki=ki_z_pos, kd=kd_z_pos,setpoint=0.5) # Default altitude setpoint

         # Velocity PID Controllers

        self.pid_vx = PIDController(kp=kp_xy_vel, ki=ki_xy_vel, kd=kd_xy_vel,setpoint=0)
        self.pid_vy = PIDController(kp=kp_xy_vel, ki=ki_xy_vel, kd=kd_xy_vel,setpoint=0)
        self.pid_vz = PIDController(kp=kp_z_vel, ki=ki_z_vel, kd=kd_z_vel,setpoint=0)

        self.pid_yaw = YawPIDController(kp=kp_yaw, ki=ki_yaw, kd=kd_yaw)
        
        # State and Setpoint variables
        self.current_pose = None
        self.current_velocity = None
        self.position_setpoint = np.array([0, 0, 2])
        self.velocity_setpoint = np.array([0.0, 0.0, 0.0])
        self.yaw_setpoint = 0

        self.g = 9.81 # Gravity

        # --- Your original cascaded loop timers ---
        rospy.Timer(rospy.Duration(1.0/100.0), self.outer_loop) # 100 Hz
        rospy.Timer(rospy.Duration(1.0/200.0), self.inner_loop) # 100 Hz

    def pose_callback(self, data):
        self.current_pose = data.pose.pose
        self.current_velocity = data.twist.twist

    def setpoint_callback(self, data):
        self.position_setpoint[0] = data.pose.position.x
        self.position_setpoint[1] = data.pose.position.y
        self.position_setpoint[2] = data.pose.position.z
        
        orientation_q = data.pose.orientation
        (_, _, self.yaw_setpoint) = euler_from_quaternion([orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w])
        self.pid_yaw.setpoint = self.yaw_setpoint

    def outer_loop(self, event):
        """ Position controller. Calculates desired velocities. """
        if self.current_pose:
            # Position error -> Velocity setpoint
            self.velocity_setpoint[0] = self.pid_px.update(self.position_setpoint[0], self.current_pose.position.x)
            self.velocity_setpoint[1] = self.pid_py.update(self.position_setpoint[1], self.current_pose.position.y)
            self.velocity_setpoint[2] = self.pid_pz.update(self.position_setpoint[2], self.current_pose.position.z)

    def inner_loop(self, event):
        """ Velocity controller. Calculates desired accelerations and converts to attitude. """
        if self.current_pose and self.current_velocity:
            # Velocity error -> Acceleration command
            ax = self.pid_vx.update(self.velocity_setpoint[0], self.current_velocity.linear.x)
            ay = self.pid_vy.update(self.velocity_setpoint[1], self.current_velocity.linear.y)
            az = self.pid_vz.update(self.velocity_setpoint[2], self.current_velocity.linear.z)

            # Yaw Control
            (current_roll, current_pitch, current_yaw) = euler_from_quaternion([self.current_pose.orientation.x, self.current_pose.orientation.y, self.current_pose.orientation.z, self.current_pose.orientation.w])
            yaw_rate_cmd = self.pid_yaw.compute_yaw_rate(self.pid_yaw.setpoint, current_yaw)
   
            ax = np.clip(ax, -7.0, 7.0)
            ay = np.clip(ay, -7.0, 7.0)
            az = np.clip(az, -7.0, 7.0)
            yaw_rate_cmd = np.clip(yaw_rate_cmd, -200, 200)


            # --- MODIFICATION 2: Convert final accelerations to attitude and publish ---
            cmd_msg = self.accelerations_to_attitude(ax, ay, az, current_roll, current_pitch, current_yaw, yaw_rate_cmd)
            self.cmd_pub.publish(cmd_msg)
        
    def accelerations_to_attitude(self, ax, ay, az, roll_world, pitch_world, yaw_world, yaw_rate_world):
        """ Converts desired world-frame accelerations to roll, pitch, and thrust commands. """
        # Compensate for gravity

        body_yaw_rate = yaw_rate_world * (np.cos(roll_world) * np.cos(pitch_world))
        

        force_world = np.array([
            self.DRONE_MASS_KG * ax,
            self.DRONE_MASS_KG * ay,
            self.DRONE_MASS_KG * (az + self.GRAVITY)
        ])

        total_force = np.linalg.norm(force_world)
        thrust_cf = int(self.HOVER_THRUST_CF * (total_force / (self.DRONE_MASS_KG * self.GRAVITY)))
        cy, sy = np.cos(yaw_world), np.sin(yaw_world)
        F_horiz_yaw_aligned = force_world[0] * cy + force_world[1] * sy
        F_side_yaw_aligned = -force_world[0] * sy + force_world[1] * cy
        F_vertical = force_world[2]
        pitch = -np.arctan2(F_horiz_yaw_aligned, F_vertical)
        roll = np.arctan2(F_side_yaw_aligned, F_vertical)

        # --- 5. Clip and Send Commands ---
        max_angle_rad = np.radians(self.MAX_ANGLE_DEG)
        roll = np.clip(roll, -max_angle_rad, max_angle_rad)
        pitch = np.clip(pitch, -max_angle_rad, max_angle_rad)
        
        max_yaw_rate_rad = np.radians(self.MAX_YAW_RATE_DEG)
        body_yaw_rate = np.clip(body_yaw_rate, -max_yaw_rate_rad, max_yaw_rate_rad)
        
        thrust_cf = int(np.clip(thrust_cf, 0, 60000))
        # Create and populate the message
        msg = RollPitchYawrateThrustCrazyflie()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "crazyflie2/base_link"
        msg.roll = np.rad2deg(roll)
        msg.pitch = np.rad2deg(pitch)
        msg.yaw_rate = np.rad2deg(body_yaw_rate)
        msg.thrust = int(thrust_cf)
        rospy.loginfo(f"[Controller] Command - Roll: {msg.roll:.2f}, Pitch: {msg.pitch:.2f}, Yaw Rate: {msg.yaw_rate:.2f}, Thrust: {msg.thrust}")
        return msg

    def run(self):
        rospy.spin()

if __name__ == '__main__':
    try:
        controller = Controller_caspid()
        controller.run()
    except rospy.ROSInterruptException:
        pass