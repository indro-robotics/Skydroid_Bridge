cmake_minimum_required(VERSION 3.8)
project(skydroid_cam_video)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(foxglove_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(pluginlib REQUIRED)
find_package(camera_calibration_parsers REQUIRED)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(GST REQUIRED IMPORTED_TARGET gstreamer-1.0 gstreamer-app-1.0 gstreamer-video-1.0)
pkg_check_modules(GST_RTSP REQUIRED IMPORTED_TARGET gstreamer-rtsp-server-1.0 gstreamer-rtsp-1.0)

# No ROS dependency: rtsp_relay links this library alone.
add_library(video_base STATIC
  src/pipeline.cpp
  src/control.cpp
  src/relay.cpp)
set_target_properties(video_base PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(video_base PUBLIC include)
target_link_libraries(video_base Threads::Threads)

add_library(video_core STATIC
  src/camera_model.cpp
  src/parameters.cpp)
set_target_properties(video_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(video_core video_base)
ament_target_dependencies(video_core sensor_msgs)

add_library(stream_core STATIC src/stream_core.cpp)
set_target_properties(stream_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(stream_core video_core PkgConfig::GST)

add_library(video_component SHARED src/video_node.cpp)
target_link_libraries(video_component stream_core PkgConfig::GST)
ament_target_dependencies(video_component rclcpp rclcpp_components rcl_interfaces sensor_msgs foxglove_msgs
  image_transport pluginlib camera_calibration_parsers)
rclcpp_components_register_nodes(video_component "skydroid_cam_video::VideoNode")

add_executable(video_node src/video_main.cpp)
target_link_libraries(video_node video_component stream_core)
ament_target_dependencies(video_node rclcpp)

add_executable(rtsp_relay src/rtsp_relay.cpp)
target_link_libraries(rtsp_relay video_base PkgConfig::GST_RTSP PkgConfig::GST)

add_executable(stream_probe src/stream_probe.cpp)
ament_target_dependencies(stream_probe rclcpp sensor_msgs foxglove_msgs)

install(TARGETS video_component DESTINATION lib)
install(TARGETS video_node rtsp_relay stream_probe DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
