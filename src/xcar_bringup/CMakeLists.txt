cmake_minimum_required(VERSION 3.8)
project(xcar_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

# 禁用 EKF 时由 odom2tf 发布里程计变换。
add_executable(odom2tf src/odom2tf.cpp)
ament_target_dependencies(odom2tf
  rclcpp tf2 nav_msgs geometry_msgs tf2_ros
)
install(TARGETS odom2tf
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/imu_repub.py
  scripts/odom_cov_repub.py
  scripts/scan_repub.py
  scripts/scan_deskew.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
