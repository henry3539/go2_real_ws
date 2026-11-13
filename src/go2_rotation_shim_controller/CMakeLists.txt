cmake_minimum_required(VERSION 3.8)
project(go2_rotation_shim_controller)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_rotation_shim_controller REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/locked_rotation_shim_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  geometry_msgs nav2_core nav2_rotation_shim_controller nav_msgs pluginlib)

pluginlib_export_plugin_description_file(nav2_core go2_rotation_shim_controller.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(FILES go2_rotation_shim_controller.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  ament_add_gtest(test_locked_rotation_state test/test_locked_rotation_state.cpp)
  if(TARGET test_locked_rotation_state)
    target_link_libraries(test_locked_rotation_state ${PROJECT_NAME})
  endif()

  # This test intentionally does not link ${PROJECT_NAME}. It verifies that
  # pluginlib discovers the installed ament-index entry and loads the shared
  # library itself.
  ament_add_gtest(test_pluginlib_discovery test/test_pluginlib_discovery.cpp)
  if(TARGET test_pluginlib_discovery)
    ament_target_dependencies(test_pluginlib_discovery nav2_core pluginlib)
  endif()
endif()

ament_export_dependencies(geometry_msgs nav2_core nav2_rotation_shim_controller nav_msgs pluginlib)
ament_package()
