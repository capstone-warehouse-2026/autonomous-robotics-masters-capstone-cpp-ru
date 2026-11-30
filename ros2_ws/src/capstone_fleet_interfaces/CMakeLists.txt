cmake_minimum_required(VERSION 3.16)
project(capstone_fleet_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JobRequest.msg" "msg/JobStatus.msg" "msg/FleetJobs.msg" "srv/SubmitJobs.srv"
  "msg/FleetStation.msg" "msg/FleetRobotState.msg" "msg/FleetState.msg"
  "msg/FleetRobotPlan.msg" "msg/FleetPlan.msg" "msg/FleetEvent.msg" "msg/FleetAssignment.msg"
  DEPENDENCIES std_msgs nav_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
