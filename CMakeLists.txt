cmake_minimum_required(VERSION 3.14)
project(euler_spiral LANGUAGES CXX)

## Define libraries
add_library(euler_spiral_lib
  src/euler_spiral.cpp
  src/fresnel_integral.cpp
)
add_library(euler_spiral::euler_spiral ALIAS euler_spiral_lib)
target_include_directories(euler_spiral_lib PUBLIC
  include
)
target_compile_features(euler_spiral_lib PUBLIC cxx_std_14)
set_target_properties(euler_spiral_lib PROPERTIES CXX_EXTENSIONS OFF)
