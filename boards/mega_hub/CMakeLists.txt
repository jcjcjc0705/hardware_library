cmake_minimum_required(VERSION 3.8)
project(mega_hub)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# mega_hub_node.py imports hub.py from its own folder; firmware/ is built with firmware.sh, not here
install(PROGRAMS scripts/mega_hub_node.py tools/hub.py tools/mega_ui.py DESTINATION lib/${PROJECT_NAME})
ament_package()
