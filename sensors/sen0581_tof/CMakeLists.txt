cmake_minimum_required(VERSION 3.8)
project(sen0581_tof)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# a010_node.py and a010_ui.py import a010.py from their own folder
install(PROGRAMS scripts/a010_node.py tools/a010.py tools/a010_ui.py DESTINATION lib/${PROJECT_NAME})
ament_package()
