cmake_minimum_required(VERSION 3.10.2)
project(atmo_robot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch models urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/atmo_morph_drive.py scripts/atmo_urdf_demo.py DESTINATION lib/${PROJECT_NAME})

# Thêm models/ và share/ vào GZ_SIM_RESOURCE_PATH (model:// và package://)
ament_environment_hooks(
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in"
  "${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.sh.in")

ament_package()
