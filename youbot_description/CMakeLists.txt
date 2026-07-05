cmake_minimum_required(VERSION 3.8)
project(youbot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
  install(
    DIRECTORY robots meshes gazebo control urdf launch rviz config worlds models
    DESTINATION share/${PROJECT_NAME}
  )
ament_package()
