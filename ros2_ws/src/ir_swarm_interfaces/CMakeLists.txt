cmake_minimum_required(VERSION 3.8)
project(ir_swarm_interfaces)

find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PoseTarget.msg"
  "msg/IrEvent.msg"
  "msg/IrStrength.msg"
  "msg/UwbPosition.msg"
  "msg/DroneState.msg"
  "msg/TxWindow.msg"
  "msg/IrDiag.msg"
  "msg/TxDiag.msg"
  DEPENDENCIES std_msgs
)

ament_package()
