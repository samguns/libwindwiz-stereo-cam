# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(windwiz_cam VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

include(GNUInstallDirs)
if(MSVC)
  add_compile_options(/utf-8 /MP)
endif()
if(WIN32)
  add_compile_definitions(NOMINMAX WIN32_LEAN_AND_MEAN)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
  set(example_dir bin)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
  set(capture_source src/backend/windows_uvc.cpp)
else()
  set(example_dir examples)
  set(capture_source src/backend/v4l2_uvc.cpp)
endif()

option(WINDWIZ_CAM_BUILD_SHARED "Build windwiz_cam as a shared library" ON)
option(WINDWIZ_CAM_BUILD_DEPTH "Build optional stereo depth/rectify/pointcloud/alignment module (requires OpenCV 4)" OFF)
option(WINDWIZ_CAM_BUILD_VIEWER "Build optional Dear ImGui desktop viewer (requires GLFW 3 + OpenGL)" OFF)
if(WINDWIZ_CAM_BUILD_SHARED)
  set(_wwc_lib_type SHARED)
else()
  set(_wwc_lib_type STATIC)
endif()

add_library(windwiz_cam ${_wwc_lib_type}
  src/error.cpp
  src/stereo_layout.cpp
  src/rgb_layout.cpp
  src/imu_parser.cpp
  src/profile.cpp
  src/rom_calibration.cpp
  src/context.cpp
  src/device.cpp
  src/sensor.cpp
  src/rgb_sensor.cpp
  src/imu_sensor.cpp
  ${capture_source}
  src/backend/usb_control.cpp
)
set_target_properties(windwiz_cam PROPERTIES
  POSITION_INDEPENDENT_CODE ON
  VERSION ${PROJECT_VERSION}
  SOVERSION 0
  OUTPUT_NAME windwiz_cam
)
add_library(wwc::windwiz_cam ALIAS windwiz_cam)

target_include_directories(windwiz_cam
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

if(WIN32)
  target_link_libraries(windwiz_cam PRIVATE mfplat mfreadwrite mf mfuuid ole32 cfgmgr32 winusb)
endif()
target_compile_options(windwiz_cam PRIVATE $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>)

# Examples
add_executable(capture_stereo examples/capture_stereo.cpp)
target_link_libraries(capture_stereo PRIVATE windwiz_cam)
set_target_properties(capture_stereo PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${example_dir})

add_executable(capture_rgb examples/capture_rgb.cpp)
target_link_libraries(capture_rgb PRIVATE windwiz_cam)
set_target_properties(capture_rgb PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${example_dir})

add_executable(capture_imu examples/capture_imu.cpp)
target_link_libraries(capture_imu PRIVATE windwiz_cam)
set_target_properties(capture_imu PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${example_dir})

add_executable(capture_all examples/capture_all.cpp)
target_link_libraries(capture_all PRIVATE windwiz_cam)
set_target_properties(capture_all PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${example_dir})

# Tests
enable_testing()
add_executable(test_frame_rows tests/test_frame_rows.cpp)
target_include_directories(test_frame_rows PRIVATE src)
add_test(NAME test_frame_rows COMMAND test_frame_rows)

option(WINDWIZ_CAM_TEST_HARDWARE_ROM "Read identity and calibration from connected cameras" OFF)
if(WINDWIZ_CAM_TEST_HARDWARE_ROM)
  add_executable(test_device_rom tests/test_device_rom.cpp)
  target_link_libraries(test_device_rom PRIVATE windwiz_cam)
  add_test(NAME test_device_rom COMMAND test_device_rom)
  set_tests_properties(test_device_rom PROPERTIES LABELS hardware TIMEOUT 60)
endif()
add_executable(test_stereo_layout tests/test_stereo_layout.cpp)
target_link_libraries(test_stereo_layout PRIVATE windwiz_cam)
add_test(NAME test_stereo_layout COMMAND test_stereo_layout)

add_executable(test_profile tests/test_profile.cpp)
target_link_libraries(test_profile PRIVATE windwiz_cam)
add_test(NAME test_profile COMMAND test_profile)

add_executable(test_rom_calibration tests/test_rom_calibration.cpp)
target_link_libraries(test_rom_calibration PRIVATE windwiz_cam)
add_test(NAME test_rom_calibration COMMAND test_rom_calibration)

add_executable(test_rgb_layout tests/test_rgb_layout.cpp)
target_link_libraries(test_rgb_layout PRIVATE windwiz_cam)
add_test(NAME test_rgb_layout COMMAND test_rgb_layout)

add_executable(test_imu_parser tests/test_imu_parser.cpp)
target_link_libraries(test_imu_parser PRIVATE windwiz_cam)
add_test(NAME test_imu_parser COMMAND test_imu_parser)

if(WINDWIZ_CAM_BUILD_DEPTH)
  find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d OPTIONAL_COMPONENTS ximgproc)
  add_library(windwiz_cam_depth ${_wwc_lib_type}
    src/depth/depth_processor.cpp
  )
  set_target_properties(windwiz_cam_depth PROPERTIES
    POSITION_INDEPENDENT_CODE ON
    VERSION ${PROJECT_VERSION}
    SOVERSION 0
    OUTPUT_NAME windwiz_cam_depth
  )
  add_library(wwc::windwiz_cam_depth ALIAS windwiz_cam_depth)
  target_link_libraries(windwiz_cam_depth
    PUBLIC windwiz_cam
    PRIVATE ${OpenCV_LIBS}
  )
  if(TARGET opencv_ximgproc)
    target_link_libraries(windwiz_cam_depth PRIVATE opencv_ximgproc)
    target_compile_definitions(windwiz_cam_depth PRIVATE WINDWIZ_CAM_HAVE_OPENCV_XIMGPROC=1)
  endif()
  target_compile_options(windwiz_cam_depth PRIVATE $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>)

  add_executable(capture_depth examples/capture_depth.cpp)
  target_link_libraries(capture_depth PRIVATE windwiz_cam_depth)
  set_target_properties(capture_depth PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/${example_dir})

  add_executable(test_depth tests/test_depth.cpp)
  target_link_libraries(test_depth PRIVATE windwiz_cam_depth)
  add_test(NAME test_depth COMMAND test_depth)

  install(TARGETS windwiz_cam_depth
    EXPORT windwiz_camTargets
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
    INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
  )
  install(TARGETS capture_depth RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

if(WINDWIZ_CAM_BUILD_VIEWER)
  add_subdirectory(tools/windwiz-cam-viewer)
endif()

# Install / package

include(CMakePackageConfigHelpers)

install(TARGETS windwiz_cam
  EXPORT windwiz_camTargets
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/windwiz_cam DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS capture_stereo capture_rgb capture_imu capture_all RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})

install(EXPORT windwiz_camTargets
  FILE windwiz_camTargets.cmake
  NAMESPACE wwc::
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/windwiz_cam
)

configure_package_config_file(
  cmake/windwiz_camConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/windwiz_camConfig.cmake
  INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/windwiz_cam
)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/windwiz_camConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/windwiz_camConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/windwiz_camConfigVersion.cmake
  DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/windwiz_cam
)

install(FILES LICENSE NOTICE THIRD_PARTY_NOTICES.md
  DESTINATION "${CMAKE_INSTALL_DATADIR}/licenses/libwindwiz-cam")
