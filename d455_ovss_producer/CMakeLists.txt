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

# ov_core/src holds sensor_stream.h. Default assumes this directory lives at
# <upstream>/tools/d455_ovss_producer/ (where apply.sh drops it); override with
# -DOV_CORE_INCLUDE=<path> when building outside that layout.
if (NOT DEFINED OV_CORE_INCLUDE)
  set(OV_CORE_INCLUDE "${CMAKE_CURRENT_SOURCE_DIR}/../../ov_core/src")
endif()
if (NOT EXISTS "${OV_CORE_INCLUDE}/utils/sensor_stream.h")
  message(FATAL_ERROR
    "ov_core/src/utils/sensor_stream.h not found under ${OV_CORE_INCLUDE} "
    "(pass -DOV_CORE_INCLUDE=<upstream>/ov_core/src)")
endif()

target_include_directories(d455_ovss_producer PRIVATE
  ${OV_CORE_INCLUDE}
  ${REALSENSE2_INCLUDE_DIR}
)
target_link_libraries(d455_ovss_producer PRIVATE ${REALSENSE2_LIBRARY})
if (APPLE)
  target_compile_options(d455_ovss_producer PRIVATE -Wno-nan-infinity-disabled)
endif()

# Calibration-export and timing tests (from this repo's checkout; the staged upstream copy
# has no tests/ directory). test_device_calib needs no camera: it builds a
# librealsense software device carrying known D455-like calibration.
option(D455_BUILD_TESTS "Build the calibration-export and timing tests" OFF)
if (D455_BUILD_TESTS)
  enable_testing()
  set(D455_TESTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../tests")
  add_executable(test_kalibr_chain "${D455_TESTS_DIR}/test_kalibr_chain.cpp")
  target_include_directories(test_kalibr_chain PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${D455_TESTS_DIR}")
  add_test(NAME kalibr_chain
           COMMAND test_kalibr_chain "${D455_TESTS_DIR}/data/kalibr_imucam_d455_stereo_frd.yaml")

  add_executable(test_device_calib "${D455_TESTS_DIR}/test_device_calib.cpp")
  target_include_directories(test_device_calib PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}" "${D455_TESTS_DIR}" ${REALSENSE2_INCLUDE_DIR})
  target_link_libraries(test_device_calib PRIVATE ${REALSENSE2_LIBRARY})
  add_test(NAME device_calib COMMAND test_device_calib)

  add_executable(test_timing "${D455_TESTS_DIR}/test_timing.cpp")
  target_include_directories(test_timing PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
  add_test(NAME timing COMMAND test_timing)

  foreach(t test_kalibr_chain test_device_calib test_timing)
    target_compile_options(${t} PRIVATE -Wall -Wextra)
  endforeach()
endif()
