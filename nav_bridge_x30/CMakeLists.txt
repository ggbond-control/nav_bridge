cmake_minimum_required(VERSION 3.8)
project(nav_bridge_x30)

find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rviz_2d_overlay_msgs REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME}_backend SHARED
  src/x30_backend.cpp
  src/action_executor.cpp
  src/udp_transport.cpp)
target_compile_features(${PROJECT_NAME}_backend PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME}_backend PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}_backend
  nav_bridge_core pluginlib rclcpp geometry_msgs std_msgs tf2 tf2_ros
  tf2_geometry_msgs rviz_2d_overlay_msgs)
target_link_libraries(${PROJECT_NAME}_backend Threads::Threads)
pluginlib_export_plugin_description_file(nav_bridge_core plugins.xml)

install(TARGETS ${PROJECT_NAME}_backend LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config test DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_program(Python3_EXECUTABLE NAMES python3)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(x30_action_deadline_test test/action_deadline_test.cpp src/action_executor.cpp)
  target_compile_features(x30_action_deadline_test PRIVATE cxx_std_17)
  target_include_directories(x30_action_deadline_test PRIVATE include)
  ament_target_dependencies(x30_action_deadline_test rclcpp)

  find_package(ament_cmake_test REQUIRED)
  ament_add_test(x30_charge_timeout_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/charge_timeout_integration.py"
      --executable "${nav_bridge_core_DIR}/../../../lib/nav_bridge_core/nav_bridge_node"
      --params-file "${CMAKE_CURRENT_SOURCE_DIR}/config/x30_params.yaml"
    TIMEOUT 45)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
