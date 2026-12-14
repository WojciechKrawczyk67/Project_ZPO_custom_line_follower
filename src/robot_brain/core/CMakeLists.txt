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

option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
    enable_testing()
    find_package(GTest REQUIRED)
    include(GoogleTest)

    add_executable(test_robot_core
        tests/test_pid.cpp
    )
    target_link_libraries(test_robot_core PRIVATE
        robot_core
        GTest::gtest
        GTest::gtest_main
    )
    gtest_discover_tests(test_robot_core)
endif()
