cmake_minimum_required(VERSION 3.8)
project(mindvision_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(mindvision_msgs REQUIRED)

# Locate MindVision Linux SDK (override via -DMVSDK_ROOT=/path/to/sdk or env MVSDK_ROOT)
set(MVSDK_ROOT "" CACHE PATH "Root directory of MindVision Linux SDK")
if(NOT MVSDK_ROOT AND DEFINED ENV{MVSDK_ROOT})
  set(MVSDK_ROOT "$ENV{MVSDK_ROOT}")
endif()

find_path(MVSDK_INCLUDE_DIR
  NAMES CameraApi.h
  HINTS
    ${MVSDK_ROOT}/include
    ${MVSDK_ROOT}
    /opt/MindVision/include
    /usr/local/include
    /usr/include
)

find_library(MVSDK_LIBRARY
  NAMES MVSDK
  HINTS
    ${MVSDK_ROOT}/lib
    ${MVSDK_ROOT}/lib/x64
    ${MVSDK_ROOT}/lib/arm64
    /opt/MindVision/lib
    /usr/local/lib
    /usr/lib
)

if(NOT MVSDK_INCLUDE_DIR OR NOT MVSDK_LIBRARY)
  message(FATAL_ERROR
    "MindVision SDK not found! Install MVSDK on Linux or pass -DMVSDK_ROOT=/path/to/mvsdk "
    "(expected CameraApi.h and libMVSDK.so)."
  )
endif()

get_filename_component(MVSDK_LIBRARY_DIR "${MVSDK_LIBRARY}" DIRECTORY)

add_executable(mindvision_camera_node
  src/main.cpp
  src/mindvision_device.cpp
  src/loaned_image_publisher.cpp
  src/mindvision_node.cpp
)

set_target_properties(mindvision_camera_node PROPERTIES
  BUILD_RPATH "${MVSDK_LIBRARY_DIR}"
  INSTALL_RPATH "${MVSDK_LIBRARY_DIR}"
)

target_include_directories(mindvision_camera_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${MVSDK_INCLUDE_DIR}
)

target_link_libraries(mindvision_camera_node
  ${MVSDK_LIBRARY}
  pthread
)

ament_target_dependencies(mindvision_camera_node
  rclcpp
  builtin_interfaces
  mindvision_msgs
)

install(TARGETS mindvision_camera_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

