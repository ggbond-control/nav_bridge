cmake_minimum_required(VERSION 3.8)
project(nav_bridge LANGUAGES NONE)

find_package(ament_cmake REQUIRED)
find_package(nav_bridge_core REQUIRED)

install(DIRECTORY include/ DESTINATION include)
ament_export_dependencies(nav_bridge_core)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

# Preserve the executable and share paths used by existing ROS deployments.
function(install_legacy_entry model_package legacy_executable plugin_class legacy_node_name)
  configure_file(scripts/backend_entry.py.in "${CMAKE_CURRENT_BINARY_DIR}/${legacy_executable}" @ONLY)
  install(PROGRAMS "${CMAKE_CURRENT_BINARY_DIR}/${legacy_executable}"
    DESTINATION lib/${PROJECT_NAME})
endfunction()

install_legacy_entry(nav_bridge_x30 x30_nav_bridge_node nav_bridge::X30Backend nav_bridge_node)
install_legacy_entry(nav_bridge_tank tank_nav_bridge_node nav_bridge::TankBackend nav_bridge_node)
install_legacy_entry(nav_bridge_r750 r750_nav_bridge_node nav_bridge::R750Backend nav_bridge_node)
install_legacy_entry(nav_bridge_cyvet cyvet_nav_bridge_node nav_bridge::CyvetBackend nav_bridge_node)
install_legacy_entry(nav_bridge_d1_max d1_max_nav_bridge_node nav_bridge::D1MaxBackend
  d1_max_nav_bridge_node)
install_legacy_entry(nav_bridge_d1_max d1_max_stair_speed_probe "" "")

install(FILES
  ../nav_bridge_x30/config/x30_params.yaml
  ../nav_bridge_tank/config/tank_params.yaml
  ../nav_bridge_tank/config/tank_readonly_params.yaml
  ../nav_bridge_r750/config/r750_params.yaml
  ../nav_bridge_cyvet/nav_bridge_cyvet/config/cyvet_params.yaml
  ../nav_bridge_cyvet/nav_bridge_cyvet/config/cyvet_cyclonedds.xml
  ../nav_bridge_d1_max/config/d1_max_params.yaml
  DESTINATION share/${PROJECT_NAME}/config)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
