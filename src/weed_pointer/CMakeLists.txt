cmake_minimum_required(VERSION 3.8)
project(weed_pointer)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetSelection.srv"
  "srv/SetDiceFaces.srv"
)

install(
  PROGRAMS scripts/weed_pointer_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME weed_pointer_node
)

install(
  PROGRAMS scripts/selection_receiver_example.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME selection_receiver_example
)

install(
  DIRECTORY launch web
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(
  FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
