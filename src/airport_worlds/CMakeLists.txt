cmake_minimum_required(VERSION 3.8)
project(airport_worlds)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
