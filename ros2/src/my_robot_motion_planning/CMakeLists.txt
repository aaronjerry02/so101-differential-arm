cmake_minimum_required(VERSION 3.8)
project(my_robot_motion_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_core REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

add_executable(pose_to_pose_demo src/pose_to_pose_demo.cpp)
target_compile_features(pose_to_pose_demo PUBLIC cxx_std_17)
ament_target_dependencies(pose_to_pose_demo
  rclcpp moveit_ros_planning_interface moveit_core geometry_msgs tf2 tf2_geometry_msgs tf2_eigen)

install(TARGETS pose_to_pose_demo DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
