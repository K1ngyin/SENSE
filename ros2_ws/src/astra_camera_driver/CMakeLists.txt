cmake_minimum_required(VERSION 3.8)
project(astra_camera_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(camera_info_manager REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core videoio calib3d)
find_package(Threads REQUIRED)

# The installer normally places OpenNI2 in the system paths. Also search the
# persistent SDK cache created by camera/install_astra_openni.sh.
get_filename_component(PROJECT_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)
set(OPENNI2_BUNDLE_ROOT "${PROJECT_ROOT}/camera/.sdk_cache/arm64_sdk")

file(GLOB_RECURSE _openni_headers
  "${OPENNI2_BUNDLE_ROOT}/OpenNI.h"
  "${OPENNI2_BUNDLE_ROOT}/*/OpenNI.h"
)
if(_openni_headers)
  list(GET _openni_headers 0 _openni_header)
  get_filename_component(OPENNI2_INCLUDE_DIR "${_openni_header}" DIRECTORY)
else()
  find_path(OPENNI2_INCLUDE_DIR
    NAMES OpenNI.h
    HINTS /usr/include/openni2 /usr/local/include/openni2 /usr/include /usr/local/include
    PATH_SUFFIXES openni2 Include Include/openni2
  )
endif()

file(GLOB_RECURSE _openni_libraries
  "${OPENNI2_BUNDLE_ROOT}/libOpenNI2.so"
  "${OPENNI2_BUNDLE_ROOT}/libOpenNI2.so.*"
  "${OPENNI2_BUNDLE_ROOT}/*/libOpenNI2.so"
  "${OPENNI2_BUNDLE_ROOT}/*/libOpenNI2.so.*"
)
if(_openni_libraries)
  list(GET _openni_libraries 0 OPENNI2_LIBRARY)
else()
  find_library(OPENNI2_LIBRARY
    NAMES OpenNI2
    HINTS /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu
    PATH_SUFFIXES lib lib64 Redist
  )
endif()

if(NOT OPENNI2_INCLUDE_DIR OR NOT OPENNI2_LIBRARY)
  message(FATAL_ERROR
    "OpenNI2 headers/library not found. Run bash camera/install_astra_openni.sh first.")
endif()

# OpenNI loads device plugins from <redist>/OpenNI2/Drivers. Use find rather
# than a CMake glob because SDK archives may contain multiple nested folders.
set(OPENNI2_REDIST_DIR "")
get_filename_component(_openni_library_real "${OPENNI2_LIBRARY}" REALPATH)
get_filename_component(_openni_library_dir "${_openni_library_real}" DIRECTORY)
if(IS_DIRECTORY "${_openni_library_dir}/OpenNI2/Drivers")
  set(OPENNI2_REDIST_DIR "${_openni_library_dir}")
endif()
find_program(OPENNI2_FIND_EXECUTABLE NAMES find)
if(NOT OPENNI2_REDIST_DIR AND OPENNI2_FIND_EXECUTABLE)
  execute_process(
    COMMAND "${OPENNI2_FIND_EXECUTABLE}"
      "${OPENNI2_BUNDLE_ROOT}"
      -type d -path "*/OpenNI2/Drivers"
      -not -ipath "*/windows/*"
      -not -ipath "*/samples/*"
      -not -ipath "*/x64*"
      -print -quit
    OUTPUT_VARIABLE _openni_driver_dirs
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_openni_driver_dirs AND IS_DIRECTORY "${_openni_driver_dirs}")
    get_filename_component(_openni2_dir "${_openni_driver_dirs}" DIRECTORY)
    get_filename_component(OPENNI2_REDIST_DIR "${_openni2_dir}" DIRECTORY)
  endif()
endif()

if(NOT OPENNI2_REDIST_DIR AND OPENNI2_FIND_EXECUTABLE)
  execute_process(
    COMMAND "${OPENNI2_FIND_EXECUTABLE}"
      /usr/lib /usr/local/lib /usr/lib/aarch64-linux-gnu
      -type d -path "*/OpenNI2/Drivers" -print -quit
    OUTPUT_VARIABLE _openni_driver_dirs
    OUTPUT_STRIP_TRAILING_WHITESPACE
    ERROR_QUIET
  )
  if(_openni_driver_dirs AND IS_DIRECTORY "${_openni_driver_dirs}")
    get_filename_component(_openni2_dir "${_openni_driver_dirs}" DIRECTORY)
    get_filename_component(OPENNI2_REDIST_DIR "${_openni2_dir}" DIRECTORY)
  endif()
endif()

if(NOT OPENNI2_REDIST_DIR AND DEFINED ENV{OPENNI2_REDIST} AND
   EXISTS "$ENV{OPENNI2_REDIST}/OpenNI2/Drivers")
  set(OPENNI2_REDIST_DIR "$ENV{OPENNI2_REDIST}")
endif()

message(STATUS "OpenNI2 library: ${OPENNI2_LIBRARY}")
message(STATUS "OpenNI2 driver redist: ${OPENNI2_REDIST_DIR}")

if(NOT OPENNI2_REDIST_DIR)
  message(WARNING "OpenNI2/Drivers directory not found during configure. The node will rely on OPENNI2_REDIST or the OpenNI default plugin path at runtime.")
endif()

add_executable(astra_camera_node src/astra_camera_node.cpp)
target_include_directories(astra_camera_node PRIVATE
  "${OPENNI2_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(astra_camera_node
  "${OPENNI2_LIBRARY}"
  ${OpenCV_LIBRARIES}
  Threads::Threads
)
ament_target_dependencies(astra_camera_node
  builtin_interfaces
  rclcpp
  std_msgs
  sensor_msgs
  cv_bridge
  camera_info_manager
)
if(OPENNI2_REDIST_DIR)
  target_compile_definitions(astra_camera_node PRIVATE
    OPENNI2_REDIST_DEFAULT=\"${OPENNI2_REDIST_DIR}\"
  )
endif()
get_filename_component(OPENNI2_LIBRARY_DIR "${OPENNI2_LIBRARY}" DIRECTORY)
set_target_properties(astra_camera_node PROPERTIES
  BUILD_RPATH "${OPENNI2_LIBRARY_DIR}"
  INSTALL_RPATH "${OPENNI2_LIBRARY_DIR}"
)

install(TARGETS astra_camera_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})

ament_package()
