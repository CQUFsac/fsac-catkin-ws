cmake_minimum_required(VERSION 3.0.2)
project(scout_imu_ins)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  sensor_msgs
)

catkin_package()

# git/拷贝后可能丢失 +x，catkin_install_python 要求脚本可执行
execute_process(COMMAND chmod +x
  ${CMAKE_CURRENT_SOURCE_DIR}/scripts/imu_path_nav.py
  ${CMAKE_CURRENT_SOURCE_DIR}/scripts/imu_path_nav
)

catkin_install_python(PROGRAMS
  scripts/imu_path_nav.py
  scripts/imu_path_nav
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config rviz paths
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

