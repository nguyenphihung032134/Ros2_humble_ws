cmake_minimum_required(VERSION 3.8)
project(robot_hardware_interface)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# include headers
include_directories(
  include
)

# --- Add executable, include MotorController.cpp ---
add_executable(contron_interface_node
  src/contron_interface_node.cpp
  src/MotorController.cpp
)

# --- Link ROS2 dependencies ---
ament_target_dependencies(contron_interface_node
  rclcpp
  geometry_msgs
  std_msgs
  sensor_msgs
)

# --- Install executable ---
install(TARGETS
  contron_interface_node
  DESTINATION lib/${PROJECT_NAME}
)

# --- Install configs + launch files ---
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
