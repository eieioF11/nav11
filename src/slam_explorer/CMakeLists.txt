cmake_minimum_required(VERSION 3.16)
project(slam_explorer VERSION 0.1.0 LANGUAGES C CXX)

option(SLAM_EXPLORER_BUILD_TESTS "Build standalone C++ unit tests for core (zero ROS required)" ON)
option(SLAM_EXPLORER_BUILD_ROS2 "Build ROS 2 ComposableNode plugin (auto-detected if ament_cmake is available)" ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)

# ==============================================================================
# 1. Pure C++17 Core Library (ZERO ROS dependencies)
# ==============================================================================
add_library(slam_explorer_core INTERFACE)
add_library(slam_explorer::core ALIAS slam_explorer_core)

target_compile_features(slam_explorer_core INTERFACE cxx_std_17)
target_include_directories(slam_explorer_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(slam_explorer_core INTERFACE Eigen3::Eigen)

if(SLAM_EXPLORER_BUILD_TESTS)
  enable_testing()
  add_executable(test_frontier_explorer_core test/test_frontier_explorer_core.cpp)
  target_link_libraries(test_frontier_explorer_core PRIVATE slam_explorer::core)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_frontier_explorer_core PRIVATE -O2 -Wall -Wextra -Wpedantic)
  endif()
  add_test(NAME test_frontier_explorer_core COMMAND test_frontier_explorer_core)
endif()

# ==============================================================================
# 2. ROS 2 ComposableNode Plugin Layer
# ==============================================================================
if(SLAM_EXPLORER_BUILD_ROS2)
  find_package(ament_cmake QUIET)
endif()

if(SLAM_EXPLORER_BUILD_ROS2 AND ament_cmake_FOUND)
  add_compile_options(-O3)
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  find_package(rclcpp REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  find_package(extension_node REQUIRED)

  add_library(frontier_explorer_component SHARED
    src/frontier_explorer_main.cpp
  )
  target_include_directories(frontier_explorer_component PRIVATE include)
  target_link_libraries(frontier_explorer_component slam_explorer::core)
  ament_target_dependencies(frontier_explorer_component
    rclcpp
    rclcpp_components
    std_msgs
    std_srvs
    geometry_msgs
    nav_msgs
    sensor_msgs
    visualization_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    extension_node
  )

  rclcpp_components_register_node(frontier_explorer_component
    PLUGIN "slam_explorer::FrontierExplorer"
    EXECUTABLE frontier_explorer
  )

  install(DIRECTORY include/
    DESTINATION include
  )

  install(TARGETS slam_explorer_core
    EXPORT export_slam_explorer_core
  )
  ament_export_targets(export_slam_explorer_core HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3)

  install(TARGETS frontier_explorer_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(TARGETS frontier_explorer
    DESTINATION lib/${PROJECT_NAME}
  )

  install(DIRECTORY config launch
    DESTINATION share/${PROJECT_NAME}/
  )

  ament_package()
endif()
