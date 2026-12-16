cmake_minimum_required(VERSION 3.16)
project(robot_brain)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(cv_bridge REQUIRED)

add_subdirectory(core)

add_executable(line_follower_node
  src/line_follower_node.cpp
)

target_compile_features(line_follower_node PRIVATE cxx_std_17)

target_link_libraries(line_follower_node
  robot_core
)

ament_target_dependencies(line_follower_node
  rclcpp
  sensor_msgs
  geometry_msgs
  cv_bridge
)

install(TARGETS line_follower_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
