cmake_minimum_required(VERSION 3.22)
project(capstone_control LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Control algorithms without ROS: path tracking, controllers, limiter, goal/progress checks.
# Shared by the node, the tests and later the MPC/PPO controllers (docs/adr/0004).
add_library(${PROJECT_NAME}_algorithms STATIC
  src/path_tracker.cpp
  src/pure_pursuit_controller.cpp
  src/command_limiter.cpp
  src/checkers.cpp)
set_target_properties(${PROJECT_NAME}_algorithms PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_algorithms PUBLIC include)
target_compile_options(${PROJECT_NAME}_algorithms PRIVATE -Wall -Wextra -Wpedantic)

# Method A (MPC): the same Controller interface, no ROS (test_mpc_controller).
add_library(${PROJECT_NAME}_mpc STATIC src/mpc_controller.cpp)
set_target_properties(${PROJECT_NAME}_mpc PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_mpc PUBLIC include)
target_link_libraries(${PROJECT_NAME}_mpc ${PROJECT_NAME}_algorithms)
target_compile_options(${PROJECT_NAME}_mpc PRIVATE -Wall -Wextra -Wpedantic)

# One FollowPath task without ROS (docs/adr/0004) and the obstacle grid conversion; tested without a graph.
add_library(${PROJECT_NAME}_follow STATIC src/follow_path_session.cpp src/obstacle_grid.cpp)
set_target_properties(${PROJECT_NAME}_follow PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_follow PUBLIC include)
target_link_libraries(${PROJECT_NAME}_follow ${PROJECT_NAME}_algorithms)
target_compile_options(${PROJECT_NAME}_follow PRIVATE -Wall -Wextra -Wpedantic)

# Node code lives in a library so that the executable and the tests share it.
add_library(${PROJECT_NAME}_core STATIC src/control_node.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC include)
target_link_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_follow ${PROJECT_NAME}_mpc)
ament_target_dependencies(${PROJECT_NAME}_core rclcpp rclcpp_action nav2_msgs nav_msgs geometry_msgs tf2_ros)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(control_node src/main.cpp)
target_link_libraries(control_node ${PROJECT_NAME}_core)
target_compile_options(control_node PRIVATE -Wall -Wextra -Wpedantic)
install(TARGETS control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  ament_add_ros_isolated_gtest(test_control_node test/test_control_node.cpp)
  # An inherited Docker domain would disable the runner's automatic isolation.
  set_tests_properties(test_control_node PROPERTIES
    ENVIRONMENT_MODIFICATION "ROS_DOMAIN_ID=unset:")
  target_link_libraries(test_control_node ${PROJECT_NAME}_core)

  # Closed-loop cases solve one MPC per period: a few seconds in Release, longer under sanitizers.
  ament_add_gtest(test_mpc_controller test/test_mpc_controller.cpp TIMEOUT 120)
  target_link_libraries(test_mpc_controller ${PROJECT_NAME}_mpc)

  # The FollowPath task and the grid conversion: pure C++, the MPC runs inside the closed-loop cases.
  ament_add_gtest(test_follow_path_session
    test/test_follow_path_session.cpp
    test/test_obstacle_grid.cpp
    test/test_fleet_tracking.cpp
    TIMEOUT 120)
  target_link_libraries(test_follow_path_session ${PROJECT_NAME}_follow ${PROJECT_NAME}_mpc)

  # Pure C++ tests of the algorithms; no ROS context needed.
  ament_add_gtest(test_control_algorithms
    test/test_path_tracker.cpp
    test/test_pure_pursuit.cpp
    test/test_limiter_and_checkers.cpp
    test/test_closed_loop.cpp)
  target_link_libraries(test_control_algorithms ${PROJECT_NAME}_algorithms)
endif()

ament_package()
