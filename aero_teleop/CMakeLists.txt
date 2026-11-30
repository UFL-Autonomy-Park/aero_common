cmake_minimum_required(VERSION 3.8)
project(aero_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_package(aero_barrier_functions REQUIRED)
find_package(aero_parameters REQUIRED)

add_executable(
    teleop_node
    src/teleop_node.cpp
    src/teleop.cpp
    include/teleop.hpp
)

ament_target_dependencies(
    teleop_node
    rclcpp
    geometry_msgs
    sensor_msgs
    aero_barrier_functions
    aero_parameters
)

add_executable(joy_router_node src/joy_router.cpp)
ament_target_dependencies(joy_router_node rclcpp sensor_msgs std_msgs aero_parameters)

target_include_directories(
    teleop_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(
    TARGETS teleop_node joy_router_node
    DESTINATION lib/${PROJECT_NAME}
)



ament_package()
