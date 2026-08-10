cmake_minimum_required(VERSION 3.0.2)
project(cuadc_visual_drop)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  mavros_msgs
  cv_bridge
  fsm_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/visual_drop_node.py
  scripts/setpoint_mux_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
