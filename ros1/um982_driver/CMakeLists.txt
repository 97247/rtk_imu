cmake_minimum_required(VERSION 3.0.2)
project(um982_driver)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_geometry_msgs
)

catkin_package()

set(CORE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../..)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${CORE_DIR}
)

add_executable(um982_node
  src/um982_node.cpp
  ${CORE_DIR}/nmea.c
  ${CORE_DIR}/ringbuf.c
  ${CORE_DIR}/uart_frame.c
)

set_source_files_properties(
  ${CORE_DIR}/nmea.c
  ${CORE_DIR}/ringbuf.c
  ${CORE_DIR}/uart_frame.c
  PROPERTIES LANGUAGE C)

target_link_libraries(um982_node ${catkin_LIBRARIES} m)

install(TARGETS um982_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
