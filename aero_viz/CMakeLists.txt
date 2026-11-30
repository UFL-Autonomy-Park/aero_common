cmake_minimum_required(VERSION 3.5)
project(aero_viz)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(aero_parameters REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(
    park_viz_node
    src/park_viz_node.cpp
    src/park_viz.cpp
    include/park_viz.hpp
)

ament_target_dependencies(
    park_viz_node
    rclcpp
    aero_parameters
    geometry_msgs
    std_msgs
    visualization_msgs
)

target_include_directories(
    park_viz_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(
    TARGETS park_viz_node
    DESTINATION lib/${PROJECT_NAME}
)



install(
  DIRECTORY rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

