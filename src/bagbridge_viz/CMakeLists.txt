cmake_minimum_required(VERSION 3.22)
project(bagbridge_viz VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BAGBRIDGE_WERROR "Treat warnings as errors" OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Woverloaded-virtual
                    $<$<BOOL:${BAGBRIDGE_WERROR}>:-Werror>)

find_package(ament_cmake REQUIRED)
find_package(bagbridge REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(object_msgs REQUIRED)
find_package(ar_track_alvar_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

set(MSG_TARGETS
  ${tf2_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${map_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${visualization_msgs_TARGETS} ${object_msgs_TARGETS} ${ar_track_alvar_msgs_TARGETS})

# Rendering library: no ROS graph needed, only messages, tf2 and OpenCV.
add_library(topdown_renderer SHARED src/topdown_renderer.cpp)
target_include_directories(topdown_renderer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(topdown_renderer PUBLIC tf2::tf2 ${MSG_TARGETS} ${OpenCV_LIBS})

add_executable(bag_render src/bag_render.cpp)
target_link_libraries(bag_render PRIVATE topdown_renderer bagbridge::bagbridge rosbag2_cpp::rosbag2_cpp rclcpp::rclcpp)

add_library(objects_to_markers SHARED src/objects_to_markers.cpp)
target_link_libraries(objects_to_markers PRIVATE rclcpp::rclcpp rclcpp_components::component ${MSG_TARGETS})
rclcpp_components_register_node(objects_to_markers
  PLUGIN "bagbridge_viz::ObjectsToMarkers"
  EXECUTABLE objects_to_markers_node)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS topdown_renderer objects_to_markers
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS bag_render DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/make_rviz_config.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_topdown_renderer test/test_topdown_renderer.cpp)
  target_link_libraries(test_topdown_renderer topdown_renderer)
endif()

ament_package()
