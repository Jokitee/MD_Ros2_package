cmake_minimum_required(VERSION 3.8)
project(mindvision_consumer_example)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(mindvision_msgs REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(raw_bayer_consumer_node
  src/main.cpp
  src/bayer_zero_copy_decoder.cpp
  src/consumer_node.cpp
)

target_include_directories(raw_bayer_consumer_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(raw_bayer_consumer_node
  ${OpenCV_LIBS}
)

ament_target_dependencies(raw_bayer_consumer_node
  rclcpp
  mindvision_msgs
)

install(TARGETS raw_bayer_consumer_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()

