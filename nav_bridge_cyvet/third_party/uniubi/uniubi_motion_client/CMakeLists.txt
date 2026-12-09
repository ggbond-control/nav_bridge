cmake_minimum_required(VERSION 3.8)
project(uniubi_motion_client)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(uniubi REQUIRED)
find_package(CycloneDDS REQUIRED)

set(native_idl_dir "${uniubi_DIR}/../native_idl")
idlc_generate(TARGET cere_motion_types
  FILES "${native_idl_dir}/MotorState.idl" "${native_idl_dir}/MotionObserved.idl"
        "${native_idl_dir}/RemoteControl.idl" "${native_idl_dir}/SensorObserved.idl"
        "${native_idl_dir}/BrainMotionState.idl"
  INCLUDES "${native_idl_dir}"
)


add_library(motion_high_level_client
  src/cere_sensor_reader.cpp
  src/system_rpc_client_base.cpp
  src/motion_high_level_client.cpp
  third_party/jsoncpp/src/lib_json/json_reader.cpp
  third_party/jsoncpp/src/lib_json/json_value.cpp
  third_party/jsoncpp/src/lib_json/json_writer.cpp
)
set_target_properties(motion_high_level_client PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(motion_high_level_client PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/jsoncpp/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(motion_high_level_client $<BUILD_INTERFACE:cere_motion_types> CycloneDDS::ddsc)
ament_target_dependencies(motion_high_level_client
  rclcpp
  uniubi
)

install(TARGETS motion_high_level_client
  EXPORT export_motion_high_level_client
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)
install(DIRECTORY third_party/jsoncpp/include/json
  DESTINATION include
)

ament_export_targets(export_motion_high_level_client HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp uniubi CycloneDDS)

if(BUILD_TESTING)
  enable_testing()
  add_executable(cere_sensor_reader_test test/cere_sensor_reader_test.cpp)
  target_include_directories(cere_sensor_reader_test PRIVATE ${CMAKE_CURRENT_BINARY_DIR})
  target_link_libraries(cere_sensor_reader_test motion_high_level_client CycloneDDS::ddsc)
  ament_target_dependencies(cere_sensor_reader_test rclcpp uniubi)
  add_test(NAME cere_sensor_reader_test COMMAND cere_sensor_reader_test)
  # Explicit lo binding isolates the test; ROS_LOCALHOST_ONLY=1 would add lo again
  # in Humble rmw_cyclonedds_cpp with CycloneDDS 0.10.x.
  string(CONCAT sensor_reader_cyclonedds_uri
    "<CycloneDDS><Domain><General>"
    "<Interfaces><NetworkInterface name='lo'/></Interfaces>"
    "<AllowMulticast>false</AllowMulticast>"
    "</General></Domain></CycloneDDS>"
  )
  set_tests_properties(cere_sensor_reader_test PROPERTIES TIMEOUT 20
    ENVIRONMENT "ROS_DOMAIN_ID=173;ROS_LOCALHOST_ONLY=0;CYCLONEDDS_URI=${sensor_reader_cyclonedds_uri}"
  )
endif()

ament_package()
