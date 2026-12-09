cmake_minimum_required(VERSION 3.8)
project(nav_bridge_core)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Match the python3 on PATH used for ROS tools, while honoring explicit overrides.
find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)

add_executable(nav_bridge_node src/nav_bridge_node.cpp)
target_include_directories(nav_bridge_node PRIVATE include)
ament_target_dependencies(nav_bridge_node
  rclcpp pluginlib geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs rcl_interfaces)
install(TARGETS nav_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_test REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)

  # Expose the mock to pluginlib in the build tree only.
  set(mock_prefix "${CMAKE_CURRENT_BINARY_DIR}/mock_plugin")
  set(mock_share "${mock_prefix}/share/${PROJECT_NAME}")
  set(mock_index "${mock_prefix}/share/ament_index/resource_index")
  configure_file(test/plugins.xml "${mock_share}/plugins.xml" COPYONLY)
  configure_file(package.xml "${mock_share}/package.xml" COPYONLY)
  file(WRITE "${mock_index}/packages/${PROJECT_NAME}" "")
  file(WRITE "${mock_index}/nav_bridge_core__pluginlib__plugin/${PROJECT_NAME}"
    "share/${PROJECT_NAME}/plugins.xml\n")

  add_library(nav_bridge_core_mock_backend SHARED test/mock_backend.cpp)
  target_include_directories(nav_bridge_core_mock_backend PRIVATE include)
  ament_target_dependencies(nav_bridge_core_mock_backend pluginlib rclcpp)
  set_target_properties(nav_bridge_core_mock_backend PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${mock_prefix}/lib")

  ament_add_test(nav_bridge_core_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/integration.py"
      "$<TARGET_FILE:nav_bridge_node>" "${mock_prefix}"
    TIMEOUT 35)
endif()

ament_package()
