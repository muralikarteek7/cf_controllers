#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped
import matplotlib.pyplot as plt
from collections import deque
import numpy as np
from tf.transformations import euler_from_quaternion
import threading

class LivePlotter:
    def __init__(self, drone_id='karteek_drone'):
        rospy.init_node('live_plotter_node', anonymous=True)

        # Data storage with a maximum length to keep plots responsive
        self.max_len = 100
        self.time_data = deque(maxlen=self.max_len)
        self.pose_x = deque(maxlen=self.max_len)
        self.pose_y = deque(maxlen=self.max_len)
        self.pose_z = deque(maxlen=self.max_len)
        self.pose_yaw = deque(maxlen=self.max_len)
        self.setpoint_x = deque(maxlen=self.max_len)
        self.setpoint_y = deque(maxlen=self.max_len)
        self.setpoint_z = deque(maxlen=self.max_len)
        self.setpoint_yaw = deque(maxlen=self.max_len)

        self.start_time = rospy.get_time()
        self.data_lock = threading.Lock()

        # Subscribers
        rospy.Subscriber('/' + drone_id + '/pose', PoseStamped, self.pose_callback)
        rospy.Subscriber('/' + drone_id + '/setpoint', PoseStamped, self.setpoint_callback)

        # Matplotlib setup
        self.fig, self.axes = plt.subplots(4, 1, figsize=(10, 8), sharex=True)
        self.fig.suptitle(f'Drone Pose vs. Setpoint ({drone_id})', fontsize=16)
        
        self.lines = {
            'pose_x': self.axes[0].plot([], [], 'r-', label='Actual X')[0],
            'setpoint_x': self.axes[0].plot([], [], 'r--', label='Setpoint X')[0],
            'pose_y': self.axes[1].plot([], [], 'g-', label='Actual Y')[0],
            'setpoint_y': self.axes[1].plot([], [], 'g--', label='Setpoint Y')[0],
            'pose_z': self.axes[2].plot([], [], 'b-', label='Actual Z')[0],
            'setpoint_z': self.axes[2].plot([], [], 'b--', label='Setpoint Z')[0],
            'pose_yaw': self.axes[3].plot([], [], 'k-', label='Actual Yaw')[0],
            'setpoint_yaw': self.axes[3].plot([], [], 'k--', label='Setpoint Yaw')[0],
        }

        self.setup_plots()

    def setup_plots(self):
        self.axes[0].set_ylabel('X Position (m)')
        self.axes[1].set_ylabel('Y Position (m)')
        self.axes[2].set_ylabel('Z Position (m)')
        self.axes[3].set_ylabel('Yaw (degrees)')
        self.axes[3].set_xlabel('Time (s)')

        for ax in self.axes:
            ax.legend()
            ax.grid(True)

    def pose_callback(self, msg):
        with self.data_lock:
            current_time = rospy.get_time() - self.start_time
            self.time_data.append(current_time)
            
            self.pose_x.append(msg.pose.position.x)
            self.pose_y.append(msg.pose.position.y)
            self.pose_z.append(msg.pose.position.z)

            orientation_q = msg.pose.orientation
            q_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            _, _, yaw = euler_from_quaternion(q_list)
            self.pose_yaw.append(np.degrees(yaw))

    def setpoint_callback(self, msg):
        # We assume setpoints arrive at roughly the same time as poses
        # and don't append to the time_data here to keep lists aligned.
        with self.data_lock:
            if not self.time_data: return # Don't process if no pose data yet

            self.setpoint_x.append(msg.pose.position.x)
            self.setpoint_y.append(msg.pose.position.y)
            self.setpoint_z.append(msg.pose.position.z)

            orientation_q = msg.pose.orientation
            q_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
            _, _, yaw = euler_from_quaternion(q_list)
            self.setpoint_yaw.append(np.degrees(yaw))
    
    def update_plot(self):
        rate = rospy.Rate(10) # 10 Hz
        while not rospy.is_shutdown():
            with self.data_lock:
                # To keep the setpoint line aligned with the pose line, we pad it if needed
                while len(self.setpoint_x) < len(self.pose_x): self.setpoint_x.appendleft(self.setpoint_x[0] if self.setpoint_x else 0)
                while len(self.setpoint_y) < len(self.pose_y): self.setpoint_y.appendleft(self.setpoint_y[0] if self.setpoint_y else 0)
                while len(self.setpoint_z) < len(self.pose_z): self.setpoint_z.appendleft(self.setpoint_z[0] if self.setpoint_z else 0)
                while len(self.setpoint_yaw) < len(self.pose_yaw): self.setpoint_yaw.appendleft(self.setpoint_yaw[0] if self.setpoint_yaw else 0)


                self.lines['pose_x'].set_data(self.time_data, self.pose_x)
                self.lines['setpoint_x'].set_data(self.time_data, self.setpoint_x)
                self.lines['pose_y'].set_data(self.time_data, self.pose_y)
                self.lines['setpoint_y'].set_data(self.time_data, self.setpoint_y)
                self.lines['pose_z'].set_data(self.time_data, self.pose_z)
                self.lines['setpoint_z'].set_data(self.time_data, self.setpoint_z)
                self.lines['pose_yaw'].set_data(self.time_data, self.pose_yaw)
                self.lines['setpoint_yaw'].set_data(self.time_data, self.setpoint_yaw)

                for ax in self.axes:
                    ax.relim()
                    ax.autoscale_view()
            
            try:
                plt.pause(0.01)
            except Exception as e:
                rospy.logwarn(f"Plotting window closed or error: {e}")
                break
            
            rate.sleep()

if __name__ == '__main__':
    try:
        plotter = LivePlotter()
        plotter.update_plot()
    except rospy.ROSInterruptException:
        print("Shutting down live plotter.")