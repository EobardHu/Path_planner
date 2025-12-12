cmake_minimum_required(VERSION 3.0.2)
project(path_planner_eval)
add_compile_options(-std=c++11)
 
## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_filters
  nav_msgs
  roscpp
  rospy
  std_msgs
  tf
  cv_bridge
  sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs nav_msgs tf message_filters
)
include_directories(
# include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
link_directories(/usr/lib/x86_64-linux-gnu)

add_executable(lidar_filter1 src/lidar_filter1.cpp)

add_executable(lidar_loc
  src/lidar_loc.cpp
)

add_dependencies(lidar_filter1 ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

add_dependencies(lidar_loc ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

## Specify libraries to link a library or executable target against
target_link_libraries(lidar_filter1
  ${catkin_LIBRARIES}
)

target_link_libraries(lidar_loc
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
catkin_install_python(PROGRAMS scripts/cordinate_publisher.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS scripts/goal_publisher.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
catkin_install_python(PROGRAMS scripts/mpc.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS
  lidar_filter1
  lidar_loc
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(FILES nav.rviz
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
)


