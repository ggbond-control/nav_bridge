cmake_minimum_required(VERSION 3.8)
project(nav_bridge_cyvet)

find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)
find_package(uniubi REQUIRED)
find_package(uniubi_motion_client REQUIRED)

add_library(${PROJECT_NAME}_backend SHARED src/cyvet_backend.cpp)
target_compile_features(${PROJECT_NAME}_backend PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME}_backend PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}_backend nav_bridge_core pluginlib rclcpp uniubi uniubi_motion_client)
target_link_libraries(${PROJECT_NAME}_backend Threads::Threads uniubi_motion_client::motion_high_level_client)
pluginlib_export_plugin_description_file(nav_bridge_core plugins.xml)

install(TARGETS ${PROJECT_NAME}_backend LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config test DESTINATION share/${PROJECT_NAME})
install(FILES ../../CYVET.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(cyvet_protocol_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/integration.py"
      --executable "${nav_bridge_core_DIR}/../../../lib/nav_bridge_core/nav_bridge_node"
      --params-file "${CMAKE_CURRENT_SOURCE_DIR}/config/cyvet_params.yaml"
    TIMEOUT 180)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(cyvet_motion_math_test test/test_motion_math.cpp)
  target_include_directories(cyvet_motion_math_test PRIVATE include)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
