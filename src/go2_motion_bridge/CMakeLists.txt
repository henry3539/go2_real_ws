cmake_minimum_required(VERSION 3.8)
project(go2_motion_bridge)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(unitree_api REQUIRED)

add_library(motion_policy src/motion_policy.cpp)
target_include_directories(motion_policy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(motion_policy PUBLIC cxx_std_17)

add_executable(go2_motion_bridge src/go2_motion_bridge.cpp)
target_link_libraries(go2_motion_bridge motion_policy)
target_include_directories(go2_motion_bridge PRIVATE include)
ament_target_dependencies(go2_motion_bridge
  action_msgs geometry_msgs lifecycle_msgs rcl_interfaces rclcpp std_msgs unitree_api)
target_compile_features(go2_motion_bridge PRIVATE cxx_std_17)

install(TARGETS motion_policy go2_motion_bridge
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include)
install(FILES README.md
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_policy test/test_motion_policy.cpp)
  target_link_libraries(test_motion_policy motion_policy)
  target_include_directories(test_motion_policy PRIVATE include)
endif()

ament_package()
