cmake_minimum_required(VERSION 3.10)
project(go2_contrl_ros1)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# scripts/build_shared.sh installs a private SDK for this deployment.
find_package(unitree_sdk2 REQUIRED CONFIG)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
  std_srvs
)
catkin_package()

include_directories(${catkin_INCLUDE_DIRS})

add_executable(cmdvel_relay src/cmdvel_relay_node.cpp)
target_link_libraries(cmdvel_relay
  ${catkin_LIBRARIES}
  unitree_sdk2
)

install(TARGETS cmdvel_relay
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
