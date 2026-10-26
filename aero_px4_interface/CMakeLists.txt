cmake_minimum_required(VERSION 3.5)
project(aero_px4_interface)

# Default to C99
if(NOT CMAKE_C_STANDARD)
    set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(aero_parameters REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH};/usr/share/cmake/geographiclib")
find_package(GeographicLib REQUIRED)

add_library(park_frame STATIC src/park_frame.cpp)
target_include_directories(park_frame PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(park_frame ${GeographicLib_LIBRARIES})
set_target_properties(park_frame PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(
    px4_interface_node
    src/px4_interface_node.cpp
    src/px4_interface.cpp
    include/px4_interface.hpp
)
target_link_libraries(px4_interface_node park_frame)

ament_target_dependencies(
    px4_interface_node
    rclcpp
    aero_parameters
    mavros_msgs
    sensor_msgs
    geometry_msgs
    geographic_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    GeographicLib
)

target_include_directories(
    px4_interface_node PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

install(
    TARGETS px4_interface_node
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}/
)

install(
    DIRECTORY param
    DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(test_park_frame test/test_park_frame.cpp)
    target_link_libraries(test_park_frame park_frame)
endif()

ament_package()
