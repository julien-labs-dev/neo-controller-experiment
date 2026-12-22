enable_language(C)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(visualization_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MovingSphere.msg" "msg/Scene.msg"
  DEPENDENCIES std_msgs geometry_msgs)
rosidl_get_typesupport_target(neo_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(neo_node ros/node.cpp)
add_executable(neo_scenario ros/scenario.cpp)
target_include_directories(neo_scenario PRIVATE examples)
foreach(node neo_node neo_scenario)
  neo_defaults(${node})
  target_link_libraries(${node} PRIVATE neo::core "${neo_typesupport}")
  ament_target_dependencies(${node} PUBLIC rclcpp rcl_interfaces builtin_interfaces
    geometry_msgs sensor_msgs std_msgs diagnostic_msgs visualization_msgs)
endforeach()
install(TARGETS neo_node neo_scenario RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS tools/view.py DESTINATION lib/${PROJECT_NAME} RENAME view)
install(DIRECTORY launch config urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(ros/test/test_feedback.py TARGET neo_feedback TIMEOUT 80)
  add_launch_test(ros/test/test_demo.py TARGET neo_demo_stack TIMEOUT 80)
  add_launch_test(ros/test/test_demo.py TARGET neo_mock_stack TIMEOUT 80)
  set_tests_properties(neo_demo_stack PROPERTIES ENVIRONMENT "NEO_TEST_STACK=demo")
  set_tests_properties(neo_mock_stack PROPERTIES ENVIRONMENT "NEO_TEST_STACK=mock")
  foreach(test neo_feedback neo_demo_stack neo_mock_stack)
    # Headless runners may have no HOME. Isolate DDS discovery and ROS logs from user sessions.
    set(test_home "${CMAKE_CURRENT_BINARY_DIR}/ros-tests/${test}")
    file(MAKE_DIRECTORY "${test_home}/log")
    set_tests_properties(${test} PROPERTIES RUN_SERIAL TRUE)
    set_property(TEST ${test} APPEND PROPERTY ENVIRONMENT
      "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" "ROS_HOME=${test_home}" "ROS_LOG_DIR=${test_home}/log")
  endforeach()
endif()

ament_export_dependencies(Eigen3 rosidl_default_runtime)
ament_export_targets(neoTargets HAS_LIBRARY_TARGET NAMESPACE neo::)
