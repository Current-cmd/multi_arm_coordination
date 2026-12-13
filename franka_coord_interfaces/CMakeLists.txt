cmake_minimum_required(VERSION 3.16)
project(franka_coord_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CoordTraj.msg"
  "msg/TrajPara.msg"
  "srv/CoordTwoTrajs.srv"
  "srv/GiveGoal.srv"
  "srv/ReadState.srv"
  "srv/SendTrajPara.srv"
  "srv/SendTwoTrajs.srv"
  DEPENDENCIES builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
