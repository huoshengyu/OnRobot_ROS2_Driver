cmake_minimum_required(VERSION 3.5)
project(onrobot_driver)

# Enable PIC for all targets
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

include_directories(
  include
)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_manager
  controller_manager_msgs
  geometry_msgs
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  std_msgs
  std_srvs
  tf2_geometry_msgs
)

# Enable serial communication for the Modbus library and build patched TCP connection in onrobot_driver.
set(MODBUS_SERIAL_COMMUNICATION ON CACHE BOOL "Enable Modbus Serial Communication" FORCE)
set(MODBUS_TCP_COMMUNICATION OFF CACHE BOOL "Disable upstream Modbus TCP; built with onrobot_driver patch" FORCE)

# Add the Modbus library as a subdirectory (builds Modbus_Core + Modbus_Serial).
add_subdirectory(include/onrobot_driver/Modbus)

add_library(onrobot_modbus_tcp STATIC
  src/modbus_tcp_connection.cpp
  include/onrobot_driver/Modbus/src/TCP/server.cpp
)
target_include_directories(onrobot_modbus_tcp
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include/onrobot_driver/Modbus/include
  PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include/onrobot_driver/Modbus/include/MB
)
target_link_libraries(onrobot_modbus_tcp
  Modbus_Core
)

# Build the hardware interface as a shared library.
add_library(onrobot_driver_plugin
  SHARED
  src/rg_hardware_interface.cpp
  src/RG.cpp
  include/onrobot_driver/TCPConnectionWrapper.hpp
  include/onrobot_driver/SerialConnectionWrapper.hpp
  include/onrobot_driver/IModbusConnection.hpp
)
target_link_libraries(onrobot_driver_plugin
  Modbus
  onrobot_modbus_tcp
)
target_include_directories(onrobot_driver_plugin
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/onrobot_driver
)
ament_target_dependencies(onrobot_driver_plugin
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)
pluginlib_export_plugin_description_file(hardware_interface rg_hardware_interface.xml)

# INSTALL
install(TARGETS onrobot_driver_plugin
  DESTINATION lib
)
install(
  DIRECTORY include/
  DESTINATION include
)

# EXPORTS
ament_export_include_directories(
  include
)
ament_export_libraries(
  onrobot_driver_plugin
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

ament_package()