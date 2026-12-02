cmake_minimum_required(VERSION 3.8)
project(steadywin_can_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ROS2 Pakete finden
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# C++ Shared Library erstellen
add_library(
  steadywin_can_hardware
  SHARED
  src/can_utils.cpp
  src/mit_control.cpp
  src/position_control.cpp
  src/steadywin_hardware.cpp
  src/steadywin_hardware_read.cpp
  src/steadywin_hardware_write.cpp
  src/velocity_control.cpp
)

# Include-Verzeichnisse bekannt machen
target_include_directories(steadywin_can_hardware PRIVATE include)

# Abhängigkeiten für die Bibliothek verknüpfen
ament_target_dependencies(
  steadywin_can_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_srvs
)

pluginlib_export_plugin_description_file(hardware_interface steadywin_hardware_plugins.xml)

# Installation von Bibliotheken, Headern und XML-Plugin-Dateien
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING
  PATTERN "*.launch.py"
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(
  TARGETS steadywin_can_hardware
  DESTINATION lib
)

install(
  FILES steadywin_hardware_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_libraries(steadywin_can_hardware)
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_srvs
)

ament_package()