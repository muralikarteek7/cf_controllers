cmake_minimum_required(VERSION 3.0.2)
project(crazy_sim)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  mav_msgs
  rospy
  sensor_msgs
)

catkin_python_setup()


catkin_package()



catkin_install_python(PROGRAMS
  scripts/low_level_controller.py
  scripts/cas_pid_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
