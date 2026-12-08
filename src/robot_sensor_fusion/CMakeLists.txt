cmake_minimum_required(VERSION 3.0.2)
project(robot_sensor_fusion)

find_package(catkin REQUIRED COMPONENTS
  rospy
  cv_bridge
  geometry_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  tf
)

catkin_package(
  CATKIN_DEPENDS rospy cv_bridge geometry_msgs sensor_msgs std_msgs visualization_msgs tf
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  scripts/camera_lidar_fusion.py
  scripts/obstacle_avoidance.py
  scripts/log_telemetry.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config rviz models
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
