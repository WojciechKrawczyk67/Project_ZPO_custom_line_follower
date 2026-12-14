cmake_minimum_required(VERSION 3.16)
project(robot_core LANGUAGES CXX)

add_library(robot_core STATIC
    src/PidController.cpp
)

target_compile_features(robot_core PUBLIC cxx_std_17)
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic)

target_include_directories(robot_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)