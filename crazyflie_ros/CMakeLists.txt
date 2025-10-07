cmake_minimum_required(VERSION 3.0.2)
project(crazyflie_ros)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  rospy
  std_msgs
  dynamic_reconfigure
)



# This makes sure setup.py is considered
catkin_python_setup()


generate_dynamic_reconfigure_options(
  cfg/PID.cfg
)



catkin_package()



catkin_install_python(PROGRAMS
  scripts/controller_node.py
  scripts/driver_node.py
  scripts/trajectory_node.py
  scripts/cas_pid_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
