cmake_minimum_required(VERSION 3.16)
project(MiniRobi CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

add_executable(minirobi_sim sim/main.cpp)

enable_testing()
add_executable(test_plant sim/test_plant.cpp)
add_test(NAME plant COMMAND test_plant)
