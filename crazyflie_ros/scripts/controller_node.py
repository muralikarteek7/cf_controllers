#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped, Accel 
from crazyflie_ros.controllers import PIDController, YawPIDController
import numpy as np
from tf.transformations import euler_from_quaternion
from dynamic_reconfigure.server import Server
from crazyflie_ros.cfg import PIDConfig
import time

class Controller:
    def __init__(self, drone_id='karteek_drone',):
        # The node name in the launch file will override this



        rospy.init_node('controller_node', anonymous=True)
        

        # Subscribers
        rospy.Subscriber('/' + drone_id + '/pose', PoseStamped, self.pose_callback)
        rospy.Subscriber('/' + drone_id + '/setpoint', PoseStamped, self.setpoint_callback)
        
        # Publisher for acceleration commands
        self.cmd_pub = rospy.Publisher('/' + drone_id + '/cmd_acc', Accel, queue_size=10)
        
        # --- CORRECTED PARAMETER LOADING ---
        # The '~' looks for parameters inside the node's private namespace
        # e.g., /controller/pid/kp_xy
        
        
        self.pid_rate = rospy.get_param('~pid/timestep', 100)  # Hz




        kp_xy = rospy.get_param('~pid/kp_xy',2.3)# 0.8)
        ki_xy = rospy.get_param('~pid/ki_xy',0)#  0.1)
        kd_xy = rospy.get_param('~pid/kd_xy',2)# 0.4)

        kp_z = rospy.get_param('~pid/kp_z',3.05)#  2.0)
        ki_z = rospy.get_param('~pid/ki_z',0)# 0.5)
        kd_z = rospy.get_param('~pid/kd_z', 2.15)#1.0)

        kp_yaw = rospy.get_param('~yaw_pid/kp', 0.2)
        ki_yaw = rospy.get_param('~yaw_pid/ki', 0.0)
        kd_yaw = rospy.get_param('~yaw_pid/kd', 0.1)


        self.pid_x = PIDController(kp=kp_xy, ki=ki_xy, kd=kd_xy, setpoint=0.0)
        self.pid_y = PIDController(kp=kp_xy, ki=ki_xy, kd=kd_xy, setpoint=0.0)
        self.pid_z = PIDController(kp=kp_z, ki=ki_z, kd=kd_z, setpoint=1.0) 



            
        self.pid_yaw = YawPIDController(kp=kp_yaw, ki=ki_yaw, kd=kd_yaw, setpoint =0.0)

        self.current_pose = None
        self.EMERGENCY_STOP = False
        self.srv = Server(PIDConfig, self.reconfigure_callback)
        rospy.loginfo(f"[Controller] PID gains loaded: Kp_xy={kp_xy}, Kp_z={kp_z}, Kp_yaw={kp_yaw}")
        

        self.pid_x_setpoint = 0
        self.pid_y_setpoint = 0
        self.pid_z_setpoint = 1.5
        self.pid_yaw.setpoint = 0



        self.start_pid = False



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

        self.pid_yaw.kp = config.kp_yaw
        self.pid_yaw.ki = config.ki_yaw
        self.pid_yaw.kd = config.kd_yaw


        self.pid_x.setpoint = config.setpoint_x
        self.pid_y.setpoint = config.setpoint_y
        self.pid_z.setpoint = config.setpoint_z 

        self.pid_yaw.setpoint = config.setpoint_yaw

        self.EMERGENCY_STOP = config.stop


        return config # Return the config object



        
    def pose_callback(self, msg):
        self.current_pose = msg.pose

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
            self.start_pid = True
        
    def run(self):
        rospy.loginfo("[Controller] Starting control loop...")
        rate = rospy.Rate(200)  # Hz

        while not rospy.is_shutdown():
            rospy.loginfo_throttle(5, "[Controller] Control loop running...")

            if self.current_pose:
                cmd_msg = Accel()
                
                # Get current yaw for the yaw controller
                orientation_q = self.current_pose.orientation
                orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
                (_, _, current_yaw) = euler_from_quaternion(orientation_list)
                
                #rospy.loginfo_throttle(5, f"[Controller] Current Position: x={self.current_pose.position.x}, y={self.current_pose.position.y}, z={self.current_pose.position.z}, yaw={np.degrees(current_yaw)}")
                # Update PID controllers
                #rospy.loginfo(f"Setpoints: x={self.pid_x.setpoint}, y={self.pid_y.setpoint}, z={self.pid_z.setpoint}, yaw={self.pid_yaw.setpoint}")

                if self.EMERGENCY_STOP:
                    ax, ay, az, yaw_rate_cmd = 0.0, 0.0, 0.0, 0.0
                else:
                    ax = self.pid_x.update(self.pid_x_setpoint, self.current_pose.position.x)
                    ay = self.pid_y.update(self.pid_y_setpoint, self.current_pose.position.y)
                    az = self.pid_z.update(self.pid_z_setpoint, self.current_pose.position.z)
                    yaw_rate_cmd = self.pid_yaw.compute_yaw_rate(self.pid_yaw.setpoint, current_yaw) # Yaw controller gives a rate command
                    
                # Populate the Accel message
                cmd_msg.linear.x = np.clip(ax, -7.0, 7.0)
                cmd_msg.linear.y = np.clip(ay, -7.0, 7.0)
                cmd_msg.linear.z = np.clip(az, -7.0, 7.0)
                # The yaw controller output is an angular velocity (yaw rate)
                # We send this as an angular acceleration for simplicity, assuming the driver can handle it.
                cmd_msg.angular.z = np.clip(yaw_rate_cmd,-200, 200)  # Limit yaw rate command
                #rospy.loginfo(f"[Controller] Acceleration Command: ax={cmd_msg.linear.x}, ay={cmd_msg.linear.y}, az={cmd_msg.linear.z}, yaw_rate={yaw_rate_cmd}")
               


                self.cmd_pub.publish(cmd_msg)
                
            rate.sleep()

if __name__ == '__main__':
    #time.sleep(1)  # Give ROS time to initialize
    try:
        controller = Controller()
        controller.run()
    except rospy.ROSInterruptException:
        pass