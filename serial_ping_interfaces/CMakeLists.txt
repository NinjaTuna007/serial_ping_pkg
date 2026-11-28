cmake_minimum_required(VERSION 3.8)
project(serial_ping_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Links.msg"
  "msg/Topics.msg"
  "srv/AcousticCommand.srv"
)

ament_package()
