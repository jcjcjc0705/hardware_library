cmake_minimum_required(VERSION 3.8)
project(wheeltec_gripper_hardware)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPENDENCIES hardware_interface pluginlib rclcpp rclcpp_lifecycle)
find_package(ament_cmake REQUIRED)
find_package(hw_transport REQUIRED)
foreach(dependency IN ITEMS ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_library(wheeltec_gripper_hardware SHARED src/wheeltec_gripper_system.cpp)
target_compile_features(wheeltec_gripper_hardware PUBLIC cxx_std_17)
target_include_directories(wheeltec_gripper_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(wheeltec_gripper_hardware hw_transport::hw_transport)
ament_target_dependencies(wheeltec_gripper_hardware ${DEPENDENCIES})
pluginlib_export_plugin_description_file(hardware_interface wheeltec_gripper_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
# Debug tools: ros2 run wheeltec_gripper_hardware <script>
install(PROGRAMS tools/gripper_tui.py tools/gripper.py DESTINATION lib/${PROJECT_NAME})
install(TARGETS wheeltec_gripper_hardware LIBRARY DESTINATION lib)

ament_package()
