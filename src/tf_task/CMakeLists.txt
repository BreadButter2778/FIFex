cmake_minimum_required(VERSION 3.8)
project(tf_task)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)             # 四元数数学：tf2::Quaternion
find_package(tf2_ros REQUIRED)         # 通信：Broadcaster / Buffer / Listener
find_package(geometry_msgs REQUIRED)   # TransformStamped
find_package(turtlesim REQUIRED)       # 第 2 题：turtlesim::msg::Pose

# ---------- 第 1 题：静态广播 ----------
add_executable(static_tf src/static_tf.cpp)
ament_target_dependencies(static_tf rclcpp tf2 tf2_ros geometry_msgs)

# ---------- 第 2 题：动态广播 ----------
add_executable(dynamic_tf src/dynamic_tf.cpp)
ament_target_dependencies(dynamic_tf rclcpp tf2 tf2_ros geometry_msgs turtlesim)

# ---------- 第 3 题：监听打印 ----------
add_executable(tf_listener src/tf_listener.cpp)
ament_target_dependencies(tf_listener rclcpp tf2 tf2_ros geometry_msgs)

install(TARGETS
  static_tf
  dynamic_tf
  tf_listener
  DESTINATION lib/${PROJECT_NAME})

ament_package()
