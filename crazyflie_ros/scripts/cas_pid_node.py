#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped, Accel, Twist
from nav_msgs.msg import Odometry 
from crazyflie_ros.controllers import PIDController, YawPIDController
import numpy as np
from tf.transformations import euler_from_quaternion
from dynamic_reconfigure.server import Server
from crazyflie_ros.cfg import PIDConfig
import time

class Controller_caspid:
    def __init__(self, drone_id='karteek_drone'):
        # The node name in the launch file will override this



        rospy.init_node('caspid_node', anonymous=True)
        

        
        # Subscribers
        rospy.Subscriber('/' + drone_id + '/odom', Odometry, self.pose_callback)
        rospy.Subscriber('/' + drone_id + '/setpoint', PoseStamped, self.setpoint_callback)
        
        # Publisher for acceleration commands
        self.cmd_pub = rospy.Publisher('/' + drone_id + '/cmd_acc', Accel, queue_size=10)
        
        # --- CORRECTED PARAMETER LOADING ---
        # The '~' looks for parameters inside the node's private namespace
        # e.g., /controller/pid/kp_xy
        



        kp_xy = rospy.get_param('~pid/kp_xy',2.3)# 0.8)
        ki_xy = rospy.get_param('~pid/ki_xy',0)#  0.1)
        kd_xy = rospy.get_param('~pid/kd_xy',2)# 0.4)

        kp_z = rospy.get_param('~pid/kp_z',3.05)#  2.0)
        ki_z = rospy.get_param('~pid/ki_z',0)# 0.5)
        kd_z = rospy.get_param('~pid/kd_z', 2.15)#1.0)

        kp_yaw = rospy.get_param('~yaw_pid/kp', 0.2)
        ki_yaw = rospy.get_param('~yaw_pid/ki', 0.0)
        kd_yaw = rospy.get_param('~yaw_pid/kd', 0.1)

        kp_vxy = rospy.get_param('~pid/kp_vxy', 25)
        ki_vxy = rospy.get_param('~pid/ki_vxy', 1)
        kd_vxy = rospy.get_param('~pid/kd_vxy', 0)

        kp_vz = rospy.get_param('~pid/kp_vz', 25)
        ki_vz = rospy.get_param('~pid/ki_vz', 15)
        kd_vz = rospy.get_param('~pid/kd_vz', 0)  

    
        self.pid_x = PIDController(kp=kp_xy, ki=ki_xy, kd=kd_xy, setpoint=0.0)
        self.pid_y = PIDController(kp=kp_xy, ki=ki_xy, kd=kd_xy, setpoint=0.0)
        self.pid_z = PIDController(kp=kp_z, ki=ki_z, kd=kd_z, setpoint=1.0) 


        self.pid_vx = PIDController(kp=kp_vxy, ki=ki_vxy, kd=kd_vxy, setpoint=0.0)
        self.pid_vy = PIDController(kp=kp_vxy, ki=ki_vxy, kd=kd_vxy, setpoint=0.0)
        self.pid_vz = PIDController(kp=kp_vz, ki=ki_vz, kd=kd_vz, setpoint=0.4) 
        
            
        self.pid_yaw = YawPIDController(kp=kp_yaw, ki=ki_yaw, kd=kd_yaw, setpoint =0.0)

        self.current_pose = None
        self.current_velocity = None
        self.EMERGENCY_STOP = False
        self.srv = Server(PIDConfig, self.reconfigure_callback)
        rospy.loginfo(f"[Controller] PID gains loaded: Kp_xy={kp_xy}, Kp_z={kp_z}, Kp_yaw={kp_yaw}")


        self.pid_x_setpoint = 0
        self.pid_y_setpoint = 0
        self.pid_z_setpoint = 0

        self.velocity_setpoint = np.zeros(3) # [vx, vy, vz]


        self.pid_yaw.setpoint = 0


        self.outer_loop_timer = rospy.Timer(rospy.Duration(1.0/50.0), self.outer_loop_callback)
        self.inner_loop_timer = rospy.Timer(rospy.Duration(1.0/200.0), self.inner_loop_callback)




    def reconfigure_callback(self, config, level):
        """This callback is called whenever a parameter is changed in the GUI"""
        rospy.loginfo("Reconfiguring PID gains...")
        self.pid_x.kp = config.kp_xy
        self.pid_x.ki = config.ki_xy
        self.pid_x.kd = config.kd_xy
        
        self.pid_y.kp = config.kp_xy
        self.pid_y.ki = config.ki_xy
        self.pid_y.kd = config.kd_xy

        self.pid_z.kp = config.kp_z
        self.pid_z.ki = config.ki_z
        self.pid_z.kd = config.kd_z

        self.pid_vx.kp = config.kp_vxy
        self.pid_vx.ki = config.ki_vxy
        self.pid_vx.kd = config.kd_vxy
        
        self.pid_vy.kp = config.kp_vxy
        self.pid_vy.ki = config.ki_vxy
        self.pid_vy.kd = config.kd_vxy

        self.pid_vz.kp = config.kp_vz
        self.pid_vz.ki = config.ki_vz
        self.pid_vz.kd = config.kd_vz


        self.pid_yaw.kp = config.kp_yaw
        self.pid_yaw.ki = config.ki_yaw
        self.pid_yaw.kd = config.kd_yaw


        self.pid_x.setpoint = config.setpoint_x
        self.pid_y.setpoint = config.setpoint_y
        self.pid_z.setpoint = config.setpoint_z 


        self.pid_vx.setpoint = config.setpoint_vx
        self.pid_vy.setpoint = config.setpoint_vy
        self.pid_vz.setpoint = config.setpoint_vz 
        self.pid_yaw.setpoint = config.setpoint_yaw

        self.EMERGENCY_STOP = config.stop


        return config # Return the config object



        
    def pose_callback(self, msg):
        self.current_pose = msg.pose.pose
        self.current_velocity = msg.twist.twist

    def setpoint_callback(self, msg):
        #rospy.loginfo(f"[Controller] New setpoint received: x={msg.pose.position.x}, y={msg.pose.position.y}, z={msg.pose.position.z}")
        if msg.pose:
            self.pid_x_setpoint = msg.pose.position.x
            self.pid_y_setpoint = msg.pose.position.y
            self.pid_z_setpoint = msg.pose.position.z
            
            # Extract yaw setpoint from the quaternion
            orientation_q = msg.pose.orientation
            orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            (_, _, yaw_setpoint) = euler_from_quaternion(orientation_list)
            self.pid_yaw.setpoint = yaw_setpoint
    

    def outer_loop_callback(self, event):
        """
        Runs at 100 Hz. Calculates the desired velocity based on position error.
        """

     
        if self.current_pose:
            rospy.logdebug("[Controller] Outer loop running...")
            vx_setpoint = self.pid_x.update(self.pid_x_setpoint, self.current_pose.position.x)
            vy_setpoint = self.pid_y.update(self.pid_y_setpoint, self.current_pose.position.y)
            vz_setpoint = self.pid_z.update(self.pid_z_setpoint, self.current_pose.position.z)
            self.velocity_setpoint = np.array([vx_setpoint, vy_setpoint, vz_setpoint])
    
    


    def inner_loop_callback(self, event):
        """
        Runs at 200 Hz. Calculates acceleration based on velocity error and publishes the command.
        """
        if self.current_pose and self.current_velocity:
            rospy.logdebug("[Controller] Inner loop running...")
            cmd_msg = Accel()

            ax = self.pid_vx.update(self.velocity_setpoint[0], self.current_velocity.linear.x)
            ay = self.pid_vy.update(self.velocity_setpoint[1], self.current_velocity.linear.y)
            az = self.pid_vz.update(self.velocity_setpoint[2], self.current_velocity.linear.z)

            # --- Yaw Control ---
            orientation_q = self.current_pose.orientation
            orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            (_, _, current_yaw) = euler_from_quaternion(orientation_list)
            yaw_rate_cmd = self.pid_yaw.compute_yaw_rate(self.pid_yaw.setpoint, current_yaw)
   
            # --- Populate and Publish Command ---
            cmd_msg.linear.x = np.clip(ax, -7.0, 7.0)
            cmd_msg.linear.y = np.clip(ay, -7.0, 7.0)
            cmd_msg.linear.z = np.clip(az, -7.0, 7.0)
            cmd_msg.angular.z = np.clip(yaw_rate_cmd, -200, 200)

            self.cmd_pub.publish(cmd_msg)
        
    def run(self):
        rospy.loginfo("[Controller] Starting control node. Handing off to timers.")
        rospy.spin()

if __name__ == '__main__':
    #time.sleep(1)  # Give ROS time to initialize
    try:
        controller = Controller_caspid()
        controller.run()
    except rospy.ROSInterruptException:
        rospy.loginfo("[Controller] Shutting down.")