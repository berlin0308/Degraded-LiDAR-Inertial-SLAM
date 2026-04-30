cmake_minimum_required(VERSION 3.8)
project(smoke_slam_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

install(DIRECTORY worlds launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  smoke_slam_sim/smoke_toggle.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME smoke_toggle
)

ament_package()
