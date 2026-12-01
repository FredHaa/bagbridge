cmake_minimum_required(VERSION 3.22)
project(bagbridge VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BAGBRIDGE_WERROR "Treat warnings as errors" OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Woverloaded-virtual
                    $<$<BOOL:${BAGBRIDGE_WERROR}>:-Werror>)

find_package(ament_cmake REQUIRED)
find_package(bagbridge_core REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_interfaces REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)

# Library: session, conversion, interface generation and the player component.
add_library(${PROJECT_NAME} SHARED
  src/any_bag.cpp
  src/bag_session.cpp
  src/converter.cpp
  src/msggen.cpp
  src/ros1_bag_player.cpp
  src/transforms.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  bagbridge_core::bagbridge_core
  ament_index_cpp::ament_index_cpp
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  ${lifecycle_msgs_TARGETS}
  rcpputils::rcpputils
  rosbag2_cpp::rosbag2_cpp
  rosbag2_storage::rosbag2_storage
  ${rosgraph_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${rosbag2_interfaces_TARGETS}
  rosidl_typesupport_introspection_cpp::rosidl_typesupport_introspection_cpp
  PRIVATE rclcpp_components::component ${OpenCV_LIBS})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "bagbridge::Ros1BagPlayer"
  EXECUTABLE ros1_bag_player)

add_executable(bagbridge_cli src/cli.cpp)
set_target_properties(bagbridge_cli PROPERTIES OUTPUT_NAME bagbridge)
target_link_libraries(bagbridge_cli PRIVATE ${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS bagbridge_cli DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(bagbridge_core ament_index_cpp rclcpp rclcpp_lifecycle lifecycle_msgs rcpputils rosbag2_cpp
                          rosbag2_interfaces rosbag2_storage rosgraph_msgs sensor_msgs rosidl_typesupport_introspection_cpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(BZip2 REQUIRED)
  find_package(PkgConfig REQUIRED)
  pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)
  find_package(std_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(tf2_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)

  ament_add_gtest(test_bagbridge test/test_convert.cpp test/test_player.cpp test/test_transforms.cpp TIMEOUT 120)
  target_link_libraries(test_bagbridge ${PROJECT_NAME} BZip2::BZip2 PkgConfig::LZ4
    ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS}
    ${tf2_msgs_TARGETS} ${visualization_msgs_TARGETS} ${OpenCV_LIBS})
endif()

ament_package()
