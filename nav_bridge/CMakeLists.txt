cmake_minimum_required(VERSION 3.8)
project(nav_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find dependencies
# Match the python3 on PATH used for ROS tools, while honoring explicit overrides.
find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
option(NAV_BRIDGE_BUILD_X30 "Build the legacy X30 node" ON)
if(NAV_BRIDGE_BUILD_X30)
  find_package(rviz_2d_overlay_msgs REQUIRED)
endif()
find_package(rcl_interfaces REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Nav bridge node executable
if(NAV_BRIDGE_BUILD_X30)
add_executable(x30_nav_bridge_node
  src/x30/x30_nav_bridge_node.cpp
  src/x30/action_executor.cpp
  src/x30/udp_transport.cpp
  src/x30/x30_nav_bridge.cpp
)

target_include_directories(x30_nav_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(x30_nav_bridge_node
  nav_bridge_core
  rclcpp
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  rviz_2d_overlay_msgs
  rcl_interfaces
)

install(TARGETS x30_nav_bridge_node
  DESTINATION lib/${PROJECT_NAME})
endif()

install(DIRECTORY include/ DESTINATION include)
ament_export_dependencies(nav_bridge_core)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# Preserve the executable and share paths used by existing ROS deployments.
function(install_legacy_entry model_package legacy_executable plugin_class legacy_node_name)
  configure_file(scripts/backend_entry.py.in "${CMAKE_CURRENT_BINARY_DIR}/${legacy_executable}" @ONLY)
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${legacy_executable}"
    DESTINATION lib/${PROJECT_NAME})
endfunction()

install_legacy_entry(nav_bridge_tank tank_nav_bridge_node nav_bridge::TankBackend nav_bridge_node)
install_legacy_entry(nav_bridge_r750 r750_nav_bridge_node nav_bridge::R750Backend nav_bridge_node)
install_legacy_entry(nav_bridge_cyvet cyvet_nav_bridge_node nav_bridge::CyvetBackend nav_bridge_node)
install_legacy_entry(nav_bridge_d1_max d1_max_nav_bridge_node nav_bridge::D1MaxBackend
  d1_max_nav_bridge_node)
install_legacy_entry(nav_bridge_d1_max d1_max_stair_speed_probe "" "")

install(FILES
  ../nav_bridge_tank/config/tank_params.yaml
  ../nav_bridge_tank/config/tank_readonly_params.yaml
  ../nav_bridge_r750/config/r750_params.yaml
  ../nav_bridge_cyvet/nav_bridge_cyvet/config/cyvet_params.yaml
  ../nav_bridge_cyvet/nav_bridge_cyvet/config/cyvet_cyclonedds.xml
  ../nav_bridge_d1_max/config/d1_max_params.yaml
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  if(NAV_BRIDGE_BUILD_X30)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(x30_action_deadline_test test/x30/action_deadline_test.cpp src/x30/action_executor.cpp)
    target_include_directories(x30_action_deadline_test PRIVATE include)
    ament_target_dependencies(x30_action_deadline_test rclcpp)
    find_package(ament_cmake_test REQUIRED)
    ament_add_test(x30_charge_timeout_integration
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/x30/charge_timeout_integration.py"
        --executable "$<TARGET_FILE:x30_nav_bridge_node>"
      TIMEOUT 45)
  endif()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
