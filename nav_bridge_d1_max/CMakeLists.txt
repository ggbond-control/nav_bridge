cmake_minimum_required(VERSION 3.8)
project(nav_bridge_d1_max)

find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(D1_MAX_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/robot_sdk"
  CACHE PATH "D1 Max RobotSDK root")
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
add_library(d1_max_robot_sdk SHARED IMPORTED)
set_target_properties(d1_max_robot_sdk PROPERTIES
  IMPORTED_LOCATION "${D1_MAX_SDK_LIBRARY}"
  INTERFACE_INCLUDE_DIRECTORIES "${D1_MAX_SDK_ROOT}/include")

add_library(${PROJECT_NAME}_backend SHARED src/d1_max_backend.cpp)
target_compile_features(${PROJECT_NAME}_backend PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME}_backend PUBLIC include)
ament_target_dependencies(${PROJECT_NAME}_backend nav_bridge_core pluginlib rclcpp sensor_msgs std_msgs)
target_link_libraries(${PROJECT_NAME}_backend d1_max_robot_sdk Threads::Threads)
set_target_properties(${PROJECT_NAME}_backend PROPERTIES INSTALL_RPATH "$ORIGIN")
pluginlib_export_plugin_description_file(nav_bridge_core plugins.xml)

# Build the manual hardware probe without registering it as an automated test.
add_executable(d1_max_stair_speed_probe test/stair_speed_probe.cpp)
target_compile_features(d1_max_stair_speed_probe PRIVATE cxx_std_17)
target_link_libraries(d1_max_stair_speed_probe PRIVATE d1_max_robot_sdk Threads::Threads)
set_target_properties(d1_max_stair_speed_probe PROPERTIES INSTALL_RPATH "$ORIGIN/..")

install(TARGETS ${PROJECT_NAME}_backend LIBRARY DESTINATION lib)
install(TARGETS d1_max_stair_speed_probe DESTINATION lib/${PROJECT_NAME})
install(FILES "${D1_MAX_SDK_LIBRARY}" DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config test DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_test REQUIRED)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(d1_max_undock_test test/undock_test.cpp)
  target_link_libraries(d1_max_undock_test ${PROJECT_NAME}_backend)
  ament_add_gtest(d1_max_gait_test test/gait_test.cpp)
  target_link_libraries(d1_max_gait_test ${PROJECT_NAME}_backend)
  ament_add_gtest(d1_max_stair_probe_test test/stair_speed_probe_test.cpp)
  target_compile_features(d1_max_stair_probe_test PRIVATE cxx_std_17)
  target_link_libraries(d1_max_stair_probe_test d1_max_robot_sdk Threads::Threads)

  find_package(ament_lint_auto REQUIRED)
  file(GLOB_RECURSE AMENT_LINT_AUTO_FILE_EXCLUDE
    RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}" "third_party/robot_sdk/include/*.hpp")
  ament_add_test(d1_max_plugin_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/integration.py"
      --executable "${nav_bridge_core_DIR}/../../../lib/nav_bridge_core/nav_bridge_node"
      --params-file "${CMAKE_CURRENT_SOURCE_DIR}/config/d1_max_params.yaml"
    TIMEOUT 35)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
