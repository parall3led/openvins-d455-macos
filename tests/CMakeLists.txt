# The C++ tests that need neither a camera nor librealsense: calibration
# geometry and YAML, sample timing, the wait for the camera. The producer's own
# CMakeLists adds these to the ones that do need librealsense.
cmake_minimum_required(VERSION 3.10)
project(d455_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(Threads REQUIRED)
enable_testing()

foreach(name kalibr_chain timing device_wait)
  add_executable(test_${name} test_${name}.cpp)
  target_include_directories(test_${name} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/../d455_ovss_producer")
  target_compile_options(test_${name} PRIVATE -Wall -Wextra)
  target_link_libraries(test_${name} PRIVATE Threads::Threads)
endforeach()
add_test(NAME kalibr_chain
         COMMAND test_kalibr_chain "${CMAKE_CURRENT_SOURCE_DIR}/data/kalibr_imucam_d455_stereo_frd.yaml")
add_test(NAME timing COMMAND test_timing)
add_test(NAME device_wait COMMAND test_device_wait)
