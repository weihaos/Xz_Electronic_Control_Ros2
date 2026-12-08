cmake_minimum_required(VERSION 3.8)
project(swerve_effort_controller LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/algorithm/dual_yaw_control.cpp
  src/algorithm/pid.cpp
  src/algorithm/swerve_kinematics.cpp
  src/task/chassis_task/swerve_chassis_controller.cpp
  src/task/gimbal_task/dual_yaw_controller.cpp
)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE src)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  ament_index_cpp
  controller_interface
  geometry_msgs
  hardware_interface
  nav_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)
target_link_libraries(${PROJECT_NAME} PRIVATE yaml-cpp)

add_executable(swerve_keyboard src/bsp/swerve_keyboard.cpp)
target_compile_features(swerve_keyboard PRIVATE cxx_std_17)
ament_target_dependencies(swerve_keyboard geometry_msgs rclcpp std_msgs)

add_executable(swerve_gamepad src/bsp/swerve_gamepad.cpp)
target_compile_features(swerve_gamepad PRIVATE cxx_std_17)
ament_target_dependencies(swerve_gamepad geometry_msgs rclcpp sensor_msgs std_msgs)

pluginlib_export_plugin_description_file(controller_interface swerve_effort_controller.xml)
install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(TARGETS swerve_keyboard swerve_gamepad RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
