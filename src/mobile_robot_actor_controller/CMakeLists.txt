cmake_minimum_required(VERSION 3.8)
project(mobile_robot_actor_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(gazebo REQUIRED)

add_library(human_actor_controller SHARED
  src/human_actor_controller.cpp
)

target_include_directories(human_actor_controller PRIVATE
  ${GAZEBO_INCLUDE_DIRS}
)

target_link_libraries(human_actor_controller
  ${GAZEBO_LIBRARIES}
)

ament_target_dependencies(human_actor_controller
  rclcpp
  std_srvs
)

install(
  TARGETS human_actor_controller
  LIBRARY DESTINATION lib
)

ament_package()
