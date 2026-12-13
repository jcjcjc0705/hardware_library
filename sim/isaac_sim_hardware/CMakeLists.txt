cmake_minimum_required(VERSION 3.8)
project(isaac_sim_hardware)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPENDENCIES hardware_interface pluginlib rclcpp rclcpp_lifecycle sensor_msgs std_msgs)
find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_library(isaac_sim_hardware SHARED src/isaac_sim_system.cpp src/isaac_sim_imu.cpp)
target_compile_features(isaac_sim_hardware PUBLIC cxx_std_17)
target_include_directories(isaac_sim_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
ament_target_dependencies(isaac_sim_hardware ${DEPENDENCIES})
pluginlib_export_plugin_description_file(hardware_interface isaac_sim_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(TARGETS isaac_sim_hardware LIBRARY DESTINATION lib)
# The motors (MIT commands -> joint torques, every physics step, for the scene's step gate) and
# the LiDARs (Isaac's scans -> the real drivers' topics and values).
install(PROGRAMS scripts/motor_model_node.py scripts/lidar_relay_node.py DESTINATION lib/${PROJECT_NAME})

ament_package()
