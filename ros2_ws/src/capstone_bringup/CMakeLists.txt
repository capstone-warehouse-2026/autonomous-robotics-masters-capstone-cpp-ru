cmake_minimum_required(VERSION 3.16)
project(capstone_bringup LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(clock_probe src/clock_probe.cpp)
target_include_directories(clock_probe PRIVATE include)
ament_target_dependencies(clock_probe rclcpp rosgraph_msgs)
target_compile_options(clock_probe PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS clock_probe DESTINATION lib/${PROJECT_NAME})

# G6 readiness gate: pure verdict logic is testable without ROS.
add_library(readiness_core STATIC src/readiness.cpp)
target_include_directories(readiness_core PUBLIC include)
target_compile_options(readiness_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(readiness_node src/readiness_main.cpp src/readiness_node.cpp)
target_link_libraries(readiness_node readiness_core)
target_include_directories(readiness_node PRIVATE include)
ament_target_dependencies(readiness_node rclcpp rosgraph_msgs nav_msgs geometry_msgs sensor_msgs
  diagnostic_msgs std_msgs)
target_compile_options(readiness_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS readiness_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(clock_progress_test test/clock_progress_test.cpp)
  target_include_directories(clock_progress_test PRIVATE include)
  target_compile_options(clock_progress_test PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME clock_progress COMMAND clock_progress_test)

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_readiness test/test_readiness.cpp)
  target_link_libraries(test_readiness readiness_core)
endif()
ament_package()
