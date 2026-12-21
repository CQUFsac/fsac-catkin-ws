cmake_minimum_required(VERSION 3.0.2)
project(racing_loc_mod)

## C++17 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf
  message_generation
)

# ============================================================
# Custom Messages
# ============================================================
add_message_files(
  FILES
  VehicleState.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

# ============================================================
# catkin_package
# ============================================================
catkin_package(
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs sensor_msgs tf message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

###########
## Build ##
###########

## loam_bridge_node
add_executable(loam_bridge_node src/loam_bridge_node.cpp)
target_link_libraries(loam_bridge_node ${catkin_LIBRARIES})
add_dependencies(loam_bridge_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## fake_localization_node (仿真定位)
add_executable(fake_localization_node src/fake_localization_node.cpp)
target_link_libraries(fake_localization_node ${catkin_LIBRARIES})
add_dependencies(fake_localization_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

#############
## Install ##
#############

install(TARGETS loam_bridge_node fake_localization_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)