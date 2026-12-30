cmake_minimum_required(VERSION 3.16)
project(MiniRobi CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

add_executable(minirobi_sim sim/main.cpp)
add_executable(model_probe sim/model_probe.cpp)

enable_testing()
add_executable(test_plant sim/test_plant.cpp)
add_test(NAME plant COMMAND test_plant)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(
    NAME model_vs_sympy
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/model/validate.py
            --probe $<TARGET_FILE:model_probe> --sim $<TARGET_FILE:minirobi_sim>
            --config ${CMAKE_SOURCE_DIR}/config/robot.cfg)
endif()
