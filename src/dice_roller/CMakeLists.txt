cmake_minimum_required(VERSION 3.8)
project(dice_roller)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(can_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(weed_pointer REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Expand.action"
  "action/Execute.action"
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(dice_roller_node src/dice_roller_node.cpp)
target_include_directories(dice_roller_node PRIVATE include)
ament_target_dependencies(dice_roller_node
  rclcpp
  rclcpp_action
  can_msgs
  std_srvs
  weed_pointer
)
target_link_libraries(dice_roller_node "${cpp_typesupport_target}")

add_executable(dice_roller_test_service_receiver src/dice_roller_test_service_receiver.cpp)
ament_target_dependencies(dice_roller_test_service_receiver
  rclcpp
  std_srvs
)

install(TARGETS
  dice_roller_node
  dice_roller_test_service_receiver
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_rotation_table test/test_rotation_table.cpp)
  target_include_directories(test_rotation_table PRIVATE include)

  ament_add_gtest(test_can_codec test/test_can_codec.cpp)
  target_include_directories(test_can_codec PRIVATE include)

  ament_add_gtest(test_gripper_protocol test/test_gripper_protocol.cpp)
  target_include_directories(test_gripper_protocol PRIVATE include)

  ament_add_gtest(test_axis_direction test/test_axis_direction.cpp)
  target_include_directories(test_axis_direction PRIVATE include)
endif()

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
