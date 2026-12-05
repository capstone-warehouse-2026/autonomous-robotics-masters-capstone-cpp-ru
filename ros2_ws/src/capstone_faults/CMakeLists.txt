cmake_minimum_required(VERSION 3.16)
project(capstone_faults LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# Decision logic of the injector without ROS: deterministic unit tests (test_fault_gate).
add_library(${PROJECT_NAME}_logic STATIC src/fault_gate.cpp)
set_target_properties(${PROJECT_NAME}_logic PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_logic PUBLIC include)
target_compile_options(${PROJECT_NAME}_logic PRIVATE -Wall -Wextra -Wpedantic)

# Node code lives in a library so that the executable and the tests share it.
add_library(${PROJECT_NAME}_core STATIC src/fault_injector_node.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC include)
ament_target_dependencies(${PROJECT_NAME}_core
  rclcpp
  rcl_interfaces
  geometry_msgs
  sensor_msgs
)
target_link_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_logic)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(fault_injector_node src/main.cpp)
target_link_libraries(fault_injector_node ${PROJECT_NAME}_core)
target_compile_options(fault_injector_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS fault_injector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# Python tools used by the fault-suite runner.
# Keep helper modules and manifest beside the executable:
# run_faults.py imports plan/reaction and reads faults_manifest.csv.
install(PROGRAMS
  tools/run_faults.py
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  tools/plan.py
  tools/managed_runtime.py
  tools/reaction.py
  tools/braking.py
  tools/faults_manifest.csv
  tools/faults_manifest.sha256
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_fault_gate test/test_fault_gate.cpp)
  target_link_libraries(test_fault_gate ${PROJECT_NAME}_logic)

  ament_add_gtest(
    test_fault_injector_node
    test/test_fault_injector_node.cpp
  )
  target_link_libraries(test_fault_injector_node ${PROJECT_NAME}_core)
endif()

ament_package()
