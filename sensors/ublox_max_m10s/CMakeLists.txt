cmake_minimum_required(VERSION 3.8)
project(ublox_max_m10s)
find_package(ament_cmake REQUIRED)
# hub_gps.py is loaded by mega_hub_node.py from here and imports ublox.py beside it
install(PROGRAMS tools/ublox.py tools/hub_gps.py tools/gps_ui.py DESTINATION lib/${PROJECT_NAME})
ament_package()
