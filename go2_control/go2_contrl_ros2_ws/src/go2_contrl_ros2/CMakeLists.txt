cmake_minimum_required(VERSION 3.10)
project(go2_contrl_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(unitree_sdk2 REQUIRED CONFIG)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(cmdvel_relay src/cmdvel_relay_node.cpp)
ament_target_dependencies(cmdvel_relay
  rclcpp
  geometry_msgs
  std_srvs
)
target_link_libraries(cmdvel_relay unitree_sdk2)
# Foxy also puts an older dds/ tree in /opt/ros/foxy/include. The SDK's
# CycloneDDS C and C++ headers must precede that tree and match sdk/lib.
target_include_directories(cmdvel_relay SYSTEM BEFORE PRIVATE
  $<TARGET_PROPERTY:unitree_sdk2,INTERFACE_INCLUDE_DIRECTORIES>
  $<TARGET_PROPERTY:ddscxx,INTERFACE_INCLUDE_DIRECTORIES>
)

install(TARGETS cmdvel_relay
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
