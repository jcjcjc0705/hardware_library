cmake_minimum_required(VERSION 3.8)
project(gp2y0a02_ir)
find_package(ament_cmake REQUIRED)
# hub_ir.py is loaded by mega_hub_node.py from here and imports ir_cal.py beside it
install(PROGRAMS tools/ir_cal.py tools/hub_ir.py tools/ir_source.py tools/ir_ui.py DESTINATION lib/${PROJECT_NAME})
ament_package()
