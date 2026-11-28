cmake_minimum_required(VERSION 3.14)
project(livox_mid360s_interface LANGUAGES C CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Threads REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  DEPENDENCIES std_msgs
)

add_executable(main
  src/main.cpp
  src/ros2_node.cpp
  lidar_interface/src/Lidar_interface.cpp
)

target_include_directories(main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/lidar_interface/include
)

target_link_libraries(main
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblivox_lidar_sdk_static.a
  Threads::Threads
)

target_link_options(main PRIVATE
  "LINKER:--exclude-libs,liblivox_lidar_sdk_static.a"
)

ament_target_dependencies(main
  rclcpp
  sensor_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(main "${cpp_typesupport_target}")

install(TARGETS main
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY src/
  DESTINATION share/${PROJECT_NAME}/config
  FILES_MATCHING PATTERN "*.json"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
