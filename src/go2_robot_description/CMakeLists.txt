cmake_minimum_required(VERSION 3.8)
project(go2_robot_description)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(unitree_go REQUIRED)

add_executable(go2_joint_state_bridge go2_joint_state_bridge.cpp)
ament_target_dependencies(go2_joint_state_bridge rclcpp sensor_msgs unitree_go)

install(TARGETS go2_joint_state_bridge
  RUNTIME DESTINATION lib/${PROJECT_NAME})

# Install the source-controlled Xacro helpers and every mesh referenced by the
# standalone description.  No build-time dependency on another workspace is
# required after these reference assets have been copied into this package.
install(DIRECTORY config launch rviz urdf xacro meshes
  DESTINATION share/${PROJECT_NAME})

ament_package()
