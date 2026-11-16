cmake_minimum_required(VERSION 3.8)
project(dm_usb2can)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hw_transport REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)

add_library(dm_usb2can SHARED src/usb2can.cpp)
target_compile_features(dm_usb2can PUBLIC cxx_std_17)
target_link_libraries(dm_usb2can hw_transport::hw_transport)
ament_target_dependencies(dm_usb2can pluginlib rclcpp)
pluginlib_export_plugin_description_file(hw_transport dm_usb2can_plugins.xml)

install(TARGETS dm_usb2can LIBRARY DESTINATION lib)

ament_package()
