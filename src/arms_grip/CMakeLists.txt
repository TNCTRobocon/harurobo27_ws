cmake_minimum_required(VERSION 3.8)
project(arms_grip)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(can_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetTargetPosition.srv"
)

add_executable(arms_grip_node
  src/arms_grip_node.cpp
)

target_compile_features(arms_grip_node PUBLIC cxx_std_17)

ament_target_dependencies(arms_grip_node
  rclcpp
  can_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)
target_link_libraries(arms_grip_node "${cpp_typesupport_target}")

install(
  TARGETS arms_grip_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
