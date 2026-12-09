cmake_minimum_required(VERSION 3.10)
project(d455_ovss_producer CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Prefer a locally-built librealsense (REALSENSE_DIR must be the repo root),
# falling back to find_package(realsense2). Set -DREALSENSE_DIR=~/realsense_build/librealsense
# to pick up the build that was validated against your D455 firmware.
if (DEFINED REALSENSE_DIR)
  set(REALSENSE2_INCLUDE_DIR "${REALSENSE_DIR}/include")
  find_library(REALSENSE2_LIBRARY NAMES realsense2
    PATHS "${REALSENSE_DIR}/build/Release" "${REALSENSE_DIR}/build" NO_DEFAULT_PATH)
  if (NOT REALSENSE2_LIBRARY)
    message(FATAL_ERROR "librealsense2 not found under ${REALSENSE_DIR}")
  endif()
  message(STATUS "Using local librealsense at ${REALSENSE_DIR} (${REALSENSE2_LIBRARY})")
else()
  find_package(realsense2 REQUIRED)
  set(REALSENSE2_INCLUDE_DIR ${realsense2_INCLUDE_DIR})
  set(REALSENSE2_LIBRARY ${realsense2_LIBRARY})
endif()

add_executable(d455_ovss_producer d455_ovss_producer.cpp)
target_include_directories(d455_ovss_producer PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../../ov_core/src
  ${REALSENSE2_INCLUDE_DIR}
)
target_link_libraries(d455_ovss_producer PRIVATE ${REALSENSE2_LIBRARY})
if (APPLE)
  target_compile_options(d455_ovss_producer PRIVATE -Wno-nan-infinity-disabled)
endif()
