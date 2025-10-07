#!/usr/bin/env python

import rospy
from geometry_msgs.msg import PoseStamped
from std_srvs.srv import Trigger, TriggerResponse
import numpy as np
import threading
from scipy.spatial.transform import Rotation as R

# --- Import the planner from your separate file ---
# Make sure 'time_planner.py' is in the same directory or in your Python path
try:
    from crazyflie_ros.time_planner import TimeOptimalPlanner
except ImportError:
    rospy.logerr("Could not import TimeOptimalPlanner. Make sure 'time_planner.py' is accessible.")
    exit()

class TrajectoryServiceNode:
    def __init__(self):
        """
        Initializes the ROS node, subscribers, publishers, and the service server.
        """
        rospy.init_node('trajectory_service_node')

        # --- State Machine ---
        # INITIALIZING: Waiting for the initial drone pose.
        # PLANNING: Have initial pose, waiting for gate poses. Publishes hover setpoint.
        # READY: Plan is complete. Publishes hover setpoint and waits for service call.
        # EXECUTING: Service called. Publishing trajectory setpoints.
        # FINISHED: Trajectory complete. Publishes final position as hover setpoint.
        self.state = "INITIALIZING"

        self.initial_pose_msg = None # Store the full PoseStamped message for hovering
        self.gate_poses = {}
        self.num_gates = 4
        self.lock = threading.Lock() # To prevent race conditions
        self.trajectory_planned = False
        self.start_time = None
        self.final_pose = None # To hover at the end

        # --- Parameters ---
        max_vel = rospy.get_param('~max_velocity', 3)
        max_accel = rospy.get_param('~max_acceleration', 15)
        self.pub_rate = rospy.get_param('~publish_rate', 100)
        self.current_iteration =0
        self.num_iterations = 4
        # Instantiate your planner
        self.planner = TimeOptimalPlanner(max_velocity=max_vel, max_acceleration=max_accel)

        # --- Publisher ---
        self.setpoint_pub = rospy.Publisher('/karteek_drone/setpoint', PoseStamped, queue_size=10)

        # --- Subscribers ---
        self.drone_sub = rospy.Subscriber('/karteek_drone/pose', PoseStamped, self.drone_pose_callback)
        self.gate_subs = []
        for i in range(1, self.num_gates + 1):
            topic = f'/gate{i}/pose'
            sub = rospy.Subscriber(topic, PoseStamped, self.gate_pose_callback, callback_args=i)
            self.gate_subs.append(sub)

        # --- Service Server (will be advertised after planning is complete) ---
        self.ready_service = None

        rospy.loginfo("Trajectory service node started. Waiting for all poses...")

    def drone_pose_callback(self, msg):
        """
        Callback to receive the drone's initial position. Changes state to PLANNING.
        """
        with self.lock:
            if self.state == "INITIALIZING":
                self.initial_pose_msg = msg
                self.initial_pose_msg.pose.position.z = self.initial_pose_msg.pose.position.z +0.8 # Ensure a minimum height
                rospy.loginfo("Received initial drone pose. State -> PLANNING.")
                self.state = "PLANNING"
                self.drone_sub.unregister() # We only need the starting pose

    def gate_pose_callback(self, msg, gate_id):
        """
        Callback to receive gate positions.
        """
        with self.lock:
            if self.state == "PLANNING" and gate_id not in self.gate_poses:
                self.gate_poses[gate_id] = msg.pose
                rospy.loginfo(f"Received pose for gate {gate_id} ({len(self.gate_poses)}/{self.num_gates} gates total).")

    def all_poses_received(self):
        """
        Checks if all required poses (drone + all gates) have been received.
        """
        with self.lock:
            return self.state == "PLANNING" and len(self.gate_poses) == self.num_gates

    def plan_trajectory(self):
        """
        Assembles the waypoints and calls the planner. Changes state to READY.
        """
        rospy.loginfo("All poses received. Planning trajectory...")

        for sub in self.gate_subs:
            sub.unregister()

        waypoints = []
        with self.lock:
            p = self.initial_pose_msg.pose
            #waypoints.append([p.position.x, p.position.y, p.position.z , p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])


            for loop in range(1):
                for i in sorted(self.gate_poses.keys()):
                    p = self.gate_poses[i]
                    waypoints.append([p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
                
            p = self.gate_poses[1]
            waypoints.append([p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
            
            f = self.initial_pose_msg.pose
            last_waypoint = [f.position.x, f.position.y, f.position.z , f.orientation.x, f.orientation.y, f.orientation.z, f.orientation.w]
            final_waypoint = last_waypoint[:]
            final_waypoint[2] = 0.1
            #waypoints.append(final_waypoint)
            
            # Store final pose for hovering at the end
            self.final_pose = PoseStamped()
            self.final_pose.header.frame_id = "map"
            self.final_pose.pose.position.x = final_waypoint[0]
            self.final_pose.pose.position.y = final_waypoint[1]
            self.final_pose.pose.position.z = final_waypoint[2]
            self.final_pose.pose.orientation.x = final_waypoint[3]
            self.final_pose.pose.orientation.y = final_waypoint[4]
            self.final_pose.pose.orientation.z = final_waypoint[5]
            self.final_pose.pose.orientation.w = final_waypoint[6]

        if self.initial_pose_msg:
            self.initial_pose_msg.header.stamp = rospy.Time.now()
            self.setpoint_pub.publish(self.initial_pose_msg)


        success = self.planner.plan(waypoints=waypoints, initial_guess_avg_velocity=1.5)

        if success:
            self.trajectory_planned = True
            self.state = "READY"
            self.ready_service = rospy.Service('~trajectory_ready', Trigger, self.handle_traj_ready_callback)
            rospy.loginfo(f"Trajectory planning successful! Total time: {self.planner.cumulative_times[-1]:.2f}s")
            rospy.loginfo("State -> READY. Publishing hover setpoint. Call '~trajectory_ready' service to start.")
        else:
            rospy.logerr("Trajectory planning FAILED! The node will not proceed.")
            self.state = "ERROR"

    def handle_traj_ready_callback(self, req):
        """
        Callback for the 'trajectory_ready' service. Triggers the execution state.
        """
        if self.state == "READY":
            self.start_time = rospy.Time.now()
            self.state = "EXECUTING"
            rospy.loginfo("Service called. State -> EXECUTING. Trajectory started.")
            return TriggerResponse(success=True, message="Trajectory execution started.")
        else:
            message = f"Cannot start trajectory, node is in state '{self.state}'."
            rospy.logwarn(message)
            return TriggerResponse(success=False, message=message)

    def run(self):
        """
        Main loop for the node. Handles state transitions and setpoint publishing.
        """
        rate = rospy.Rate(self.pub_rate)

        while not rospy.is_shutdown():
            if self.state == "PLANNING":
                if self.all_poses_received():
                    self.plan_trajectory()
                # Publish initial pose to hover while waiting for gates
                if self.initial_pose_msg:
                    self.initial_pose_msg.header.stamp = rospy.Time.now()
                    self.setpoint_pub.publish(self.initial_pose_msg)

            elif self.state == "READY":
                # Publish initial pose to hover while waiting for service call
                self.initial_pose_msg.header.stamp = rospy.Time.now()
                self.setpoint_pub.publish(self.initial_pose_msg)

            elif self.state == "EXECUTING":
                elapsed_time = ((rospy.Time.now() - self.start_time).to_sec())/2
                
                if elapsed_time > self.planner.cumulative_times[-1]:
                    rospy.loginfo("iteration completed")
                    if self.current_iteration >= self.num_iterations:
                        self.state = "FINISHED"
                        rospy.loginfo("Trajectory finished. State -> FINISHED.")
                        continue
                    else:
                        self.start_time = rospy.Time.now()
                        self.current_iteration = self.current_iteration+1
                        elapsed_time = ((rospy.Time.now() - self.start_time).to_sec())/3.5


                setpoint = self.planner.evaluate(elapsed_time)
                if setpoint:
                    msg = PoseStamped()
                    msg.header.stamp = rospy.Time.now()
                    msg.header.frame_id = "map" # Or your relevant frame
                    
                    msg.pose.position.x = setpoint['pos'][0]
                    msg.pose.position.y = setpoint['pos'][1]
                    msg.pose.position.z = setpoint['pos'][2]
                    
                    quat = R.from_euler('z', setpoint['yaw'], degrees=False).as_quat()
                    msg.pose.orientation.x = quat[0]
                    msg.pose.orientation.y = quat[1]
                    msg.pose.orientation.z = quat[2]
                    msg.pose.orientation.w = quat[3]
                    
                    self.setpoint_pub.publish(msg)
            
            elif self.state == "FINISHED":
                # Hover at the final position
                self.final_pose.header.stamp = rospy.Time.now()
                self.setpoint_pub.publish(self.final_pose)

            rate.sleep()

if __name__ == '__main__':
    try:
        node = TrajectoryServiceNode()
        node.run() # The main loop is now inside the run method
    except rospy.ROSInterruptException:
        pass

