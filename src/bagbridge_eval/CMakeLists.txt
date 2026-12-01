cmake_minimum_required(VERSION 3.22)
project(bagbridge_eval VERSION 0.1.0 LANGUAGES CXX)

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
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(ar_track_alvar_msgs REQUIRED)
find_package(object_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Evaluation library: metrics and geometry, independent of how the data arrives.
add_library(${PROJECT_NAME} SHARED
  src/assignment.cpp
  src/calibration.cpp
  src/clear_mot.cpp
  src/proxemics.cpp
  src/svg_plot.cpp
  src/tracking_eval.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC
  bagbridge::bagbridge tf2::tf2 Eigen3::Eigen
  ${ar_track_alvar_msgs_TARGETS} ${object_msgs_TARGETS})

add_library(mot_evaluator_component SHARED src/mot_evaluator_node.cpp)
target_link_libraries(mot_evaluator_component PUBLIC ${PROJECT_NAME} rclcpp::rclcpp
  ${diagnostic_msgs_TARGETS} ${std_srvs_TARGETS} PRIVATE rclcpp_components::component)
rclcpp_components_register_node(mot_evaluator_component
  PLUGIN "bagbridge_eval::MotEvaluatorNode"
  EXECUTABLE mot_evaluator)

foreach(tool mot_eval proxemics_eval marker_calibration)
  add_executable(${tool} src/${tool}_main.cpp)
  target_link_libraries(${tool} PRIVATE ${PROJECT_NAME})
endforeach()
target_link_libraries(proxemics_eval PRIVATE ${std_msgs_TARGETS})
target_link_libraries(marker_calibration PRIVATE rclcpp::rclcpp ${tf2_msgs_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} mot_evaluator_component EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS mot_eval proxemics_eval marker_calibration DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(bagbridge tf2 Eigen3 ar_track_alvar_msgs object_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bagbridge_eval
    test/test_assignment.cpp
    test/test_clear_mot.cpp
    test/test_calibration.cpp
    test/test_proxemics.cpp
    test/test_mot_evaluator_node.cpp
    TIMEOUT 120)
  target_link_libraries(test_bagbridge_eval ${PROJECT_NAME} mot_evaluator_component)
  target_compile_definitions(test_bagbridge_eval PRIVATE
    BAGBRIDGE_EVAL_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_package()
