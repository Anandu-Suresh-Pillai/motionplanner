cmake_minimum_required(VERSION 3.16)
project(motionplanner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
# Default to Release so timings are meaningful (override with -DCMAKE_BUILD_TYPE=Debug)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

enable_testing()

find_package(ur_rtde REQUIRED)
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nlohmann_json REQUIRED)

# ---------------------------------------------------------------------------
# Executables
# ---------------------------------------------------------------------------
add_library(ik
  src/ik.cpp
)

add_library(math_utilities
src/math_utilities.cpp
)

add_library(statemachine
src/statemachine.cpp
)

add_library(robotdriver
src/robotdriver.cpp
)

add_library(motion_planner
src/motion_planner.cpp
)

add_library(config_reader
src/config_reader.cpp
)

###########################################################
# executables
###########################################################

add_executable(simple_test
tests/simple_motion_planner_test.cpp
)

add_executable(stress_test
tests/claude_stress_test.cpp
)

target_include_directories(ik
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(statemachine
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(robotdriver
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(motion_planner
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_include_directories(config_reader
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_include_directories(math_utilities
  PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include
)


target_link_libraries(ik

PUBLIC Eigen3::Eigen math_utilities config_reader
)

target_link_libraries(math_utilities

PUBLIC Eigen3::Eigen
)

target_link_libraries(robotdriver

PUBLIC ur_rtde::rtde
)

target_link_libraries(config_reader

PUBLIC nlohmann_json::nlohmann_json
)

target_link_libraries(statemachine

PUBLIC robotdriver
)

target_link_libraries(motion_planner

PUBLIC ik statemachine math_utilities config_reader
)

target_link_libraries(simple_test

PUBLIC motion_planner robotdriver config_reader
)

target_link_libraries(stress_test

PUBLIC motion_planner robotdriver config_reader
)