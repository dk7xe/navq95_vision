cmake_minimum_required(VERSION 3.16)
project(navq95_vision CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0 cairo)

# TensorFlow Lite comes with the board image: library and headers, no CMake package.
find_library(TFLITE_LIB NAMES tensorflow-lite REQUIRED)
find_path(TFLITE_INCLUDE_DIR NAMES tensorflow/lite/interpreter.h REQUIRED)

add_executable(vision_node src/vision_node.cpp)
target_include_directories(vision_node PRIVATE include ${TFLITE_INCLUDE_DIR})
target_link_libraries(vision_node PkgConfig::GST ${TFLITE_LIB})
ament_target_dependencies(vision_node rclcpp sensor_msgs std_msgs vision_msgs)

add_executable(image_node src/image_node.cpp)
target_link_libraries(image_node PkgConfig::GST)
ament_target_dependencies(image_node rclcpp sensor_msgs)

install(TARGETS vision_node image_node DESTINATION lib/${PROJECT_NAME})

ament_package()
