cmake_minimum_required(VERSION 3.16)
project(cognitive3d_ros_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Event.msg
  srv/StartSession.srv
  srv/EndSession.srv
  srv/StartClip.srv
  srv/EndClip.srv
  srv/SendClip.srv
  DEPENDENCIES builtin_interfaces geometry_msgs
)

install(FILES LICENSE DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
