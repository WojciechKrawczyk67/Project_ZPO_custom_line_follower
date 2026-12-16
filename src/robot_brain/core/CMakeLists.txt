cmake_minimum_required(VERSION 3.16)
project(robot_core LANGUAGES CXX)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


find_package(OpenCV REQUIRED)

add_library(robot_core STATIC
    src/PidController.cpp
    src/OpenCvLineDetector.cpp
    src/LineFollowerBrain.cpp
    src/RobotCore.cpp
)



target_compile_features(robot_core PUBLIC cxx_std_17)
target_compile_options(robot_core PRIVATE -Wall -Wextra -Wpedantic)

target_include_directories(robot_core PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(robot_core PUBLIC ${OpenCV_LIBS})

option(BUILD_TESTING "Build unit tests" ON)
if(BUILD_TESTING)
    enable_testing()
    find_package(GTest REQUIRED)
    include(GoogleTest)

    add_executable(test_robot_core
        tests/test_pid.cpp
        tests/test_detector.cpp
        tests/test_brain.cpp
    )

    target_link_libraries(test_robot_core PRIVATE
        robot_core
        GTest::gtest
        GTest::gmock
        GTest::gtest_main
    )
    gtest_discover_tests(test_robot_core)
endif()

