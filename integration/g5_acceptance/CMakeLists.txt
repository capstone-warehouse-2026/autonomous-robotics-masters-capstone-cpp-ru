cmake_minimum_required(VERSION 3.22)
project(g5_acceptance LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
get_filename_component(REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(MISSION "${REPO_ROOT}/ros2_ws/src/capstone_mission")
set(BENCHMARK "${REPO_ROOT}/ros2_ws/src/capstone_benchmark")
find_package(yaml-cpp REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(GTest REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Compile the production sources, not a second implementation of the algorithms.
add_library(g5_dispatch STATIC
  "${MISSION}/src/domain.cpp" "${MISSION}/src/dispatch.cpp"
  "${BENCHMARK}/src/episode.cpp")
target_include_directories(g5_dispatch PUBLIC "${MISSION}/include" "${BENCHMARK}/include")
target_link_libraries(g5_dispatch PUBLIC yaml-cpp)
target_compile_options(g5_dispatch PRIVATE -Wall -Wextra -Wpedantic)
foreach(program dispatch_benchmark aggregate_dispatch mission_metrics)
  if(program STREQUAL "aggregate_dispatch")
    set(source aggregate)
  else()
    set(source "${program}")
  endif()
  add_executable(${program} "${BENCHMARK}/src/${source}.cpp")
  target_link_libraries(${program} PRIVATE g5_dispatch OpenSSL::Crypto)
endforeach()
enable_testing()
add_executable(test_dispatch
  "${MISSION}/test/test_dispatch.cpp" "${MISSION}/test/test_dqn.cpp"
  "${BENCHMARK}/test/test_episode.cpp")
target_compile_definitions(test_dispatch PRIVATE CAPSTONE_MISSION_SOURCE_DIR="${MISSION}")
target_link_libraries(test_dispatch PRIVATE g5_dispatch GTest::gtest_main)
add_test(NAME dispatch_and_metrics COMMAND test_dispatch)
add_test(NAME ledger_validation COMMAND ${Python3_EXECUTABLE}
  "${BENCHMARK}/test/test_mission_metrics.py" $<TARGET_FILE:mission_metrics>)
add_test(NAME suite_validation COMMAND ${Python3_EXECUTABLE}
  "${CMAKE_CURRENT_SOURCE_DIR}/test_suite.py")
