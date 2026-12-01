cmake_minimum_required(VERSION 3.22)
project(bagbridge_core VERSION 0.1.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(BAGBRIDGE_WERROR "Treat warnings as errors" OFF)
option(BAGBRIDGE_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

find_package(ament_cmake REQUIRED)
find_package(BZip2 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LZ4 REQUIRED IMPORTED_TARGET liblz4)

add_library(bagbridge_core_options INTERFACE)
target_compile_options(bagbridge_core_options INTERFACE
  -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wold-style-cast -Wcast-align
  -Wunused -Woverloaded-virtual -Wnull-dereference -Wimplicit-fallthrough
  $<$<BOOL:${BAGBRIDGE_WERROR}>:-Werror>
  $<$<BOOL:${BAGBRIDGE_SANITIZE}>:-fsanitize=address,undefined -fno-omit-frame-pointer>)
target_link_options(bagbridge_core_options INTERFACE
  $<$<BOOL:${BAGBRIDGE_SANITIZE}>:-fsanitize=address,undefined>)

add_library(bagbridge_core SHARED
  src/bag_reader.cpp
  src/mapped_file.cpp
  src/msg_spec.cpp
  src/translator.cpp
  src/type_mapping.cpp)
add_library(bagbridge_core::bagbridge_core ALIAS bagbridge_core)
target_include_directories(bagbridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(bagbridge_core PUBLIC cxx_std_20)
# Compression libraries are implementation details of the shared library, so they stay private.
target_link_libraries(bagbridge_core PRIVATE BZip2::BZip2 PkgConfig::LZ4 $<BUILD_INTERFACE:bagbridge_core_options>)

# bagbridge/core/testing.hpp (a ROS1 bag writer for tests) is installed too; code that includes
# it must link bz2 and lz4 itself.
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY test/data/ DESTINATION share/${PROJECT_NAME}/test_data)
install(TARGETS bagbridge_core EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib ARCHIVE DESTINATION lib RUNTIME DESTINATION bin)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bagbridge_core
    test/test_msg_spec.cpp
    test/test_type_mapping.cpp
    test/test_translator.cpp
    test/test_bag_reader.cpp)
  target_link_libraries(test_bagbridge_core bagbridge_core BZip2::BZip2 PkgConfig::LZ4 bagbridge_core_options)
  target_compile_definitions(test_bagbridge_core PRIVATE
    BAGBRIDGE_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
endif()

ament_package()
