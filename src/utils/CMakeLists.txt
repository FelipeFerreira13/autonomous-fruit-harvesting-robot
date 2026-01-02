cmake_minimum_required(VERSION 3.8)
project(utils)

find_package(ament_cmake REQUIRED)

add_library(utils src/UtilsGeneral.cpp)

target_include_directories(utils PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS utils
  EXPORT utilsTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(utilsTargets HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()