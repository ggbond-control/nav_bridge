cmake_minimum_required(VERSION 3.8)
project(nav_bridge_tank)

find_program(Python3_EXECUTABLE NAMES python3)
find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(CURL REQUIRED IMPORTED_TARGET libcurl)
pkg_check_modules(JSONCPP REQUIRED IMPORTED_TARGET jsoncpp)

add_library(${PROJECT_NAME}_backend SHARED src/tank_backend.cpp)
target_compile_features(${PROJECT_NAME}_backend PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME}_backend PRIVATE include)
ament_target_dependencies(${PROJECT_NAME}_backend nav_bridge_core pluginlib rclcpp)
target_link_libraries(${PROJECT_NAME}_backend Threads::Threads PkgConfig::CURL PkgConfig::JSONCPP)
pluginlib_export_plugin_description_file(nav_bridge_core plugins.xml)

install(TARGETS ${PROJECT_NAME}_backend LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config test DESTINATION share/${PROJECT_NAME})
install(FILES ../TANK.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(tank_protocol_integration
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/test/integration.py"
      --executable "${nav_bridge_core_DIR}/../../../lib/nav_bridge_core/nav_bridge_node"
      --params-file "${CMAKE_CURRENT_SOURCE_DIR}/config/tank_params.yaml"
    TIMEOUT 120)

  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
