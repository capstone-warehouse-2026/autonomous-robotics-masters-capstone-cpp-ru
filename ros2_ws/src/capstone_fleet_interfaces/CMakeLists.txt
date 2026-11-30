cmake_minimum_required(VERSION 3.16)
project(capstone_fleet_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JobRequest.msg" "msg/JobStatus.msg" "msg/FleetJobs.msg" "srv/SubmitJobs.srv"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
