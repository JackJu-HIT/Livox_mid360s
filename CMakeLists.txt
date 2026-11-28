cmake_minimum_required(VERSION 3.10)
project(livox_mid360s_interface LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_executable(main
  src/main.cpp
  lidar_interface/src/Lidar_interface.cpp
)

target_include_directories(main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/lidar_interface/include
)

target_link_libraries(main PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/lib/liblivox_lidar_sdk_static.a
  Threads::Threads
)
