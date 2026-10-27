cmake_minimum_required(VERSION 3.8)
project(amr_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MechanismCommand.msg"
  "msg/FirmwareDiagnostics.msg"
  "msg/LightCommand.msg"
  "msg/SafetyState.msg"
  "msg/MechanismState.msg"
  "msg/BatteryState.msg"
  "msg/SystemStatus.msg"
  DEPENDENCIES builtin_interfaces
)

install(FILES LightCommand.md WheelOdometry.md SafetyState.md MechanismState.md BatteryState.md SystemStatus.md 接口规划.md DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
