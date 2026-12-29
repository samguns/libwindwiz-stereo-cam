# SPDX-License-Identifier: Apache-2.0

include(FetchContent)

find_package(OpenGL REQUIRED)
if(MSVC AND GLFW_ROOT)
  add_library(glfw STATIC IMPORTED)
  set_target_properties(glfw PROPERTIES
    IMPORTED_LOCATION "${GLFW_ROOT}/lib-vc2022/glfw3.lib"
    INTERFACE_INCLUDE_DIRECTORIES "${GLFW_ROOT}/include")
else()
  find_package(glfw3 3.3 REQUIRED)
endif()

# Headless viewer utility library + unit test (no display required)
add_library(windwiz_cam_viewer_utils STATIC
  viewer_utils.cpp
  session_io.cpp
  i18n.cpp
)
target_include_directories(windwiz_cam_viewer_utils PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(windwiz_cam_viewer_utils PRIVATE $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>)

add_executable(test_viewer_utils test_viewer_utils.cpp)
target_link_libraries(test_viewer_utils PRIVATE windwiz_cam_viewer_utils)
add_test(NAME test_viewer_utils COMMAND test_viewer_utils)

# Dear ImGui (fetched only when WINDWIZ_CAM_BUILD_VIEWER=ON)
FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.91.6
  GIT_SHALLOW TRUE
)
FetchContent_MakeAvailable(imgui)

add_library(windwiz_imgui STATIC
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_opengl3.cpp
)
target_include_directories(windwiz_imgui PUBLIC
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
)
target_link_libraries(windwiz_imgui PUBLIC glfw OpenGL::GL)

add_executable(windwiz-cam-viewer main.cpp)
target_link_libraries(windwiz-cam-viewer PRIVATE
  windwiz_cam_viewer_utils
  windwiz_imgui
  windwiz_cam
)
if(WINDWIZ_CAM_BUILD_DEPTH)
  target_link_libraries(windwiz-cam-viewer PRIVATE windwiz_cam_depth)
  target_compile_definitions(windwiz-cam-viewer PRIVATE WINDWIZ_CAM_VIEWER_WITH_DEPTH=1)
endif()
target_compile_options(windwiz-cam-viewer PRIVATE $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall;-Wextra;-Wpedantic>)
set_target_properties(windwiz-cam-viewer PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
)

install(TARGETS windwiz-cam-viewer RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
