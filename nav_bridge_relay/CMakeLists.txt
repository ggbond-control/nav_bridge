cmake_minimum_required(VERSION 3.8)
project(nav_bridge_relay)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)

add_library(nav_bridge_relay_cdr_tcp_input SHARED src/cdr_tcp_input.cpp)
target_include_directories(nav_bridge_relay_cdr_tcp_input PRIVATE include src)
ament_target_dependencies(nav_bridge_relay_cdr_tcp_input rclcpp pluginlib)

add_executable(nav_bridge_relay_node src/relay_node.cpp)
target_include_directories(nav_bridge_relay_node PRIVATE include src)
ament_target_dependencies(nav_bridge_relay_node rclcpp pluginlib)

add_executable(cdr_tcp_sender src/cdr_tcp_sender.cpp)
target_include_directories(cdr_tcp_sender PRIVATE include src)
ament_target_dependencies(cdr_tcp_sender rclcpp)

install(TARGETS nav_bridge_relay_cdr_tcp_input nav_bridge_relay_node cdr_tcp_sender
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/install_relay_service.sh DESTINATION share/${PROJECT_NAME}/scripts)
pluginlib_export_plugin_description_file(nav_bridge_relay plugins.xml)
ament_export_include_directories(include)
ament_export_dependencies(rclcpp pluginlib)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(nav_bridge_relay_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND /usr/bin/env python3 "${CMAKE_CURRENT_SOURCE_DIR}/test/integration.py"
      "$<TARGET_FILE:cdr_tcp_sender>" "$<TARGET_FILE:nav_bridge_relay_node>"
    TIMEOUT 75)
endif()

ament_package()
