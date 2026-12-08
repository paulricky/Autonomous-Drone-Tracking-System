cmake_minimum_required(VERSION 3.16)
project(flight_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FlightControllerStatus.msg" "msg/PlannerStatus.msg"
  "msg/TrajectoryPoint.msg" "msg/TimedTrajectory.msg" "msg/VehicleState.msg" "msg/ControlCommand.msg"
  "msg/MspRawTelemetry.msg"
  "msg/GroundObservation.msg"
  "msg/MspControllerIdentity.msg"
  "action/NavigateToPose.action"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
