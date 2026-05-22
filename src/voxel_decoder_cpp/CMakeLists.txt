cmake_minimum_required(VERSION 3.5)
project(voxel_decoder_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(go2_interfaces REQUIRED)

# wasmtime C API
set(WASMTIME_DIR "/opt/wasmtime")
find_library(WASMTIME_LIB wasmtime PATHS ${WASMTIME_DIR}/lib REQUIRED)

add_executable(voxel_decoder_node src/voxel_decoder_node.cpp)

target_include_directories(voxel_decoder_node PRIVATE
  include
  ${WASMTIME_DIR}/include
)

target_link_libraries(voxel_decoder_node ${WASMTIME_LIB})

ament_target_dependencies(voxel_decoder_node
  rclcpp
  sensor_msgs
  go2_interfaces
)

install(TARGETS voxel_decoder_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
