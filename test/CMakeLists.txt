cmake_minimum_required(VERSION 3.14)
project(euler_spiral_test LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(EULER_SPIRAL_BUILD_GUI "Build the GUI demo (requires OpenGL, GLEW and GLFW)" OFF)

add_subdirectory(.. euler_spiral_lib)

add_executable(regression_test src/regression_test.cpp)
target_link_libraries(regression_test euler_spiral_lib)

enable_testing()
add_test(NAME regression_test COMMAND regression_test)

## Programs which print curves
add_executable(euler_spiral_test src/euler_spiral_test.cpp)
target_link_libraries(euler_spiral_test euler_spiral_lib)

add_executable(biarc_test src/biarc_test.cpp)
target_link_libraries(biarc_test euler_spiral_lib)

add_executable(demo ../demo/demo_parameter_estimation.cpp)
target_link_libraries(demo euler_spiral_lib)

add_executable(demo_anime ../demo/demo_parameter_estimation_anime.cpp)
target_link_libraries(demo_anime euler_spiral_lib)

if(EULER_SPIRAL_BUILD_GUI)
  find_package(OpenGL REQUIRED)
  find_package(GLEW REQUIRED)
  find_package(glfw3 REQUIRED)

  ## add imgui as a library
  add_library(imgui STATIC
    src/imgui/imgui.cpp
    src/imgui/imgui_demo.cpp
    src/imgui/imgui_draw.cpp
    src/imgui/imgui_widgets.cpp
    src/imgui/imgui_impl_glfw.cpp
    src/imgui/imgui_impl_opengl3.cpp
  )
  target_link_libraries(imgui PUBLIC GLEW::GLEW glfw OpenGL::GL)
  target_compile_definitions(imgui PUBLIC IMGUI_IMPL_OPENGL_LOADER_GLEW)

  add_executable(euler_spiral src/main.cpp)
  target_link_libraries(euler_spiral imgui euler_spiral_lib)
endif()
