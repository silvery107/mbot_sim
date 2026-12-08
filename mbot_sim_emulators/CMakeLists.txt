cmake_minimum_required(VERSION 3.8)
project(mbot_sim_emulators)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mbot_interfaces REQUIRED)
find_package(yaml-cpp REQUIRED)

# yaml-cpp 0.8 (Jazzy) exports yaml-cpp::yaml-cpp, 0.7 (Humble) exports yaml-cpp.
if(TARGET yaml-cpp::yaml-cpp)
  set(YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
  set(YAML_CPP_TARGET yaml-cpp)
endif()

# ROS-free helpers (header only).
add_library(emulator_helpers INTERFACE)
target_include_directories(emulator_helpers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(emulator_helpers INTERFACE ${YAML_CPP_TARGET})

add_executable(base_emulator src/base_emulator.cpp)
target_link_libraries(base_emulator
  emulator_helpers
  rclcpp::rclcpp
  tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS}
  ${mbot_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS})

add_executable(lidar_emulator src/lidar_emulator.cpp)
target_link_libraries(lidar_emulator
  emulator_helpers
  rclcpp::rclcpp
  tf2::tf2
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS})

add_executable(camera_relay src/camera_relay.cpp)
target_link_libraries(camera_relay
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS})

install(TARGETS base_emulator lidar_emulator camera_relay
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_emulator_helpers
    test/test_kinematics.cpp
    test/test_pose_buffer.cpp
    test/test_occupancy_grid.cpp
    test/test_scan_model.cpp)
  target_link_libraries(test_emulator_helpers emulator_helpers)
endif()

ament_package()
