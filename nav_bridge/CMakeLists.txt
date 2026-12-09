cmake_minimum_required(VERSION 3.8)
project(nav_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Keep legacy backends using the canonical interface during the staged migration.
include_directories("${CMAKE_CURRENT_SOURCE_DIR}/../nav_bridge_core/include")

# Find dependencies
# Match the python3 on PATH used for ROS tools, while honoring explicit overrides.
find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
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
find_package(Threads REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# D1 Max SDK is shipped as architecture-specific prebuilt libraries.  Keep the
# X30-only build usable on machines where the SDK is not installed, while
# allowing ARM64 deployments to enable the backend explicitly.
option(NAV_BRIDGE_BUILD_D1_MAX "Build the D1 Max RobotBackend" OFF)
set(D1_MAX_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/robot_sdk"
    CACHE PATH "Vendored D1 Max RobotSDK root")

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

if(NAV_BRIDGE_BUILD_D1_MAX)
  if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64|ARM64")
    set(D1_MAX_SDK_ARCH aarch64)
  elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|amd64|AMD64")
    set(D1_MAX_SDK_ARCH x86_64)
  else()
    message(FATAL_ERROR "Unsupported D1 Max SDK architecture: ${CMAKE_SYSTEM_PROCESSOR}")
  endif()

  set(D1_MAX_SDK_LIBRARY "${D1_MAX_SDK_ROOT}/lib/${D1_MAX_SDK_ARCH}/librobot_sdk.so.0.2.1")
  if(NOT EXISTS "${D1_MAX_SDK_LIBRARY}")
    message(FATAL_ERROR "D1 Max SDK library not found: ${D1_MAX_SDK_LIBRARY}")
  endif()

  add_library(nav_bridge_d1_max_backend STATIC src/d1_max/d1_max_backend.cpp)
  target_include_directories(nav_bridge_d1_max_backend PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    "${D1_MAX_SDK_ROOT}/include")
  target_link_libraries(nav_bridge_d1_max_backend PUBLIC "${D1_MAX_SDK_LIBRARY}" Threads::Threads)
  target_compile_features(nav_bridge_d1_max_backend PUBLIC cxx_std_17)
  set_target_properties(nav_bridge_d1_max_backend PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    BUILD_RPATH "${D1_MAX_SDK_ROOT}/lib/${D1_MAX_SDK_ARCH}")
  install(TARGETS nav_bridge_d1_max_backend
    ARCHIVE DESTINATION lib)

  add_executable(d1_max_nav_bridge_node src/d1_max/d1_max_nav_bridge_node.cpp)
  target_include_directories(d1_max_nav_bridge_node PRIVATE
    "${D1_MAX_SDK_ROOT}/include")
  ament_target_dependencies(d1_max_nav_bridge_node
    rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs rcl_interfaces)
  target_link_libraries(d1_max_nav_bridge_node nav_bridge_d1_max_backend)
  set_target_properties(d1_max_nav_bridge_node PROPERTIES
    BUILD_RPATH "${D1_MAX_SDK_ROOT}/lib/${D1_MAX_SDK_ARCH}"
    INSTALL_RPATH "$ORIGIN/..")
  install(TARGETS d1_max_nav_bridge_node
    DESTINATION lib/${PROJECT_NAME})

  # Manual hardware probe: built with D1 support, never registered with CTest.
  add_executable(d1_max_stair_speed_probe test/d1_max/stair_speed_probe.cpp)
  target_include_directories(d1_max_stair_speed_probe SYSTEM PRIVATE
    "${D1_MAX_SDK_ROOT}/include")
  target_link_libraries(d1_max_stair_speed_probe PRIVATE "${D1_MAX_SDK_LIBRARY}" Threads::Threads)
  set_target_properties(d1_max_stair_speed_probe PROPERTIES
    BUILD_RPATH "${D1_MAX_SDK_ROOT}/lib/${D1_MAX_SDK_ARCH}"
    INSTALL_RPATH "$ORIGIN/..")
  install(TARGETS d1_max_stair_speed_probe DESTINATION lib/${PROJECT_NAME})
  install(FILES "${D1_MAX_SDK_LIBRARY}"
    DESTINATION lib
    RENAME librobot_sdk.so.0.2.1)
endif()

option(NAV_BRIDGE_BUILD_CYVET "Build the UniUbi Cyvet backend" OFF)
if(NAV_BRIDGE_BUILD_CYVET)
  find_package(uniubi REQUIRED)
  find_package(uniubi_motion_client REQUIRED)
  add_library(nav_bridge_cyvet_backend STATIC src/cyvet/cyvet_backend.cpp)
  target_include_directories(nav_bridge_cyvet_backend PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(nav_bridge_cyvet_backend rclcpp uniubi uniubi_motion_client)
  target_link_libraries(nav_bridge_cyvet_backend Threads::Threads uniubi_motion_client::motion_high_level_client)
  add_executable(cyvet_nav_bridge_node src/cyvet/cyvet_nav_bridge_node.cpp)
  ament_target_dependencies(cyvet_nav_bridge_node
    rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs rcl_interfaces)
  target_link_libraries(cyvet_nav_bridge_node nav_bridge_cyvet_backend)
  install(TARGETS nav_bridge_cyvet_backend ARCHIVE DESTINATION lib)
  install(TARGETS cyvet_nav_bridge_node DESTINATION lib/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(cyvet_motion_math_test test/cyvet/test_motion_math.cpp)
    target_include_directories(cyvet_motion_math_test PRIVATE include)
    find_package(Python3 REQUIRED COMPONENTS Interpreter)
    ament_add_test(cyvet_protocol_integration
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/cyvet/integration.py"
        --executable "$<TARGET_FILE:cyvet_nav_bridge_node>"
      TIMEOUT 180)

  endif()
endif()
if(NAV_BRIDGE_BUILD_CYVET)
  install(FILES ../CYVET.md DESTINATION share/${PROJECT_NAME})
endif()

option(NAV_BRIDGE_BUILD_TANK "Build the TANK HTTP chassis backend" OFF)
if(NAV_BRIDGE_BUILD_TANK)
  find_package(CURL REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(TANK_JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)
  add_library(nav_bridge_tank_backend STATIC src/tank/tank_backend.cpp)
  target_include_directories(nav_bridge_tank_backend PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(nav_bridge_tank_backend PUBLIC CURL::libcurl PkgConfig::TANK_JSONCPP Threads::Threads)
  add_executable(tank_nav_bridge_node src/tank/tank_nav_bridge_node.cpp)
  ament_target_dependencies(tank_nav_bridge_node
    rclcpp geometry_msgs std_msgs std_srvs rcl_interfaces)
  target_link_libraries(tank_nav_bridge_node nav_bridge_tank_backend)
  install(TARGETS nav_bridge_tank_backend ARCHIVE DESTINATION lib)
  install(TARGETS tank_nav_bridge_node DESTINATION lib/${PROJECT_NAME})
  install(FILES ../TANK.md DESTINATION share/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_test REQUIRED)
    ament_add_test(tank_protocol_integration
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/tank/integration.py"
        --executable "$<TARGET_FILE:tank_nav_bridge_node>"
      TIMEOUT 120)
  endif()
endif()

option(NAV_BRIDGE_BUILD_R750 "Build the R750 serial chassis backend" OFF)
if(NAV_BRIDGE_BUILD_R750)
  add_library(nav_bridge_r750_backend STATIC src/r750/r750_backend.cpp)
  target_include_directories(nav_bridge_r750_backend PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_link_libraries(nav_bridge_r750_backend PUBLIC Threads::Threads)
  add_executable(r750_nav_bridge_node src/r750/r750_nav_bridge_node.cpp)
  ament_target_dependencies(r750_nav_bridge_node
    rclcpp geometry_msgs std_msgs std_srvs rcl_interfaces)
  target_link_libraries(r750_nav_bridge_node nav_bridge_r750_backend)
  install(TARGETS nav_bridge_r750_backend ARCHIVE DESTINATION lib)
  install(TARGETS r750_nav_bridge_node DESTINATION lib/${PROJECT_NAME})
  install(FILES ../R750.md DESTINATION share/${PROJECT_NAME})
  if(BUILD_TESTING)
    find_package(ament_cmake_test REQUIRED)
    ament_add_test(r750_protocol_integration
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/r750/integration.py"
        --executable "$<TARGET_FILE:r750_nav_bridge_node>"
      TIMEOUT 120)
  endif()
endif()

install(DIRECTORY include/
  DESTINATION include
  PATTERN "robot_backend.hpp" EXCLUDE)
install(FILES ../nav_bridge_core/include/nav_bridge_core/robot_backend.hpp
  DESTINATION include/nav_bridge)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/)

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
  if(NAV_BRIDGE_BUILD_D1_MAX)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(d1_max_undock_test test/d1_max/undock_test.cpp)
    target_link_libraries(d1_max_undock_test nav_bridge_d1_max_backend)
    ament_add_gtest(d1_max_gait_test test/d1_max/gait_test.cpp)
    target_link_libraries(d1_max_gait_test nav_bridge_d1_max_backend)
    ament_add_gtest(d1_max_stair_probe_test test/d1_max/stair_speed_probe_test.cpp)
    target_include_directories(d1_max_stair_probe_test SYSTEM PRIVATE "${D1_MAX_SDK_ROOT}/include")
    target_link_libraries(d1_max_stair_probe_test "${D1_MAX_SDK_LIBRARY}" Threads::Threads)
  endif()
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
