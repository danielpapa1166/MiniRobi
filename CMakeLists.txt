cmake_minimum_required(VERSION 3.16)
project(MiniRobi CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

add_library(minirobi_controller INTERFACE)
target_include_directories(minirobi_controller INTERFACE controller)

add_executable(minirobi_sim sim/main.cpp)
target_link_libraries(minirobi_sim PRIVATE minirobi_controller)
add_executable(model_probe sim/model_probe.cpp)

enable_testing()
add_executable(test_plant sim/test_plant.cpp)
add_test(NAME plant COMMAND test_plant)

add_executable(test_pid controller/test_pid.cpp)
target_link_libraries(test_pid PRIVATE minirobi_controller)
add_test(NAME pid COMMAND test_pid)

add_executable(test_cascade controller/test_cascade.cpp)
target_link_libraries(test_cascade PRIVATE minirobi_controller)
add_test(NAME cascade COMMAND test_cascade)

add_executable(test_lqr controller/test_lqr.cpp)
target_link_libraries(test_lqr PRIVATE minirobi_controller)
add_test(NAME lqr COMMAND test_lqr)

add_executable(test_longitudinal_reference
               controller/test_longitudinal_reference.cpp)
target_link_libraries(test_longitudinal_reference PRIVATE minirobi_controller)
add_test(NAME longitudinal_reference COMMAND test_longitudinal_reference)

add_executable(test_setup sim/test_setup.cpp)
target_link_libraries(test_setup PRIVATE minirobi_controller)
add_test(NAME setup
         COMMAND test_setup ${CMAKE_SOURCE_DIR}/config/robot.cfg)

add_executable(test_closed_loop sim/test_closed_loop.cpp)
target_link_libraries(test_closed_loop PRIVATE minirobi_controller)
add_test(NAME closed_loop
         COMMAND test_closed_loop ${CMAKE_SOURCE_DIR}/config/robot.cfg)
add_test(NAME closed_loop_lqr
         COMMAND test_closed_loop ${CMAKE_SOURCE_DIR}/config/robot.cfg
                 --controller 3)
add_test(NAME closed_loop_lqr_opposite
         COMMAND test_closed_loop ${CMAKE_SOURCE_DIR}/config/robot.cfg
                 --controller 3 --opposite-lean)

foreach(SCENARIO forward reverse reversal pushes)
  add_test(NAME closed_loop_lqr_${SCENARIO}
           COMMAND test_closed_loop ${CMAKE_SOURCE_DIR}/config/robot.cfg
                   --scenario ${SCENARIO})
endforeach()

find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  add_test(
    NAME model_vs_sympy
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/model/validate.py
            --probe $<TARGET_FILE:model_probe> --sim $<TARGET_FILE:minirobi_sim>
            --config ${CMAKE_SOURCE_DIR}/config/robot.cfg)

  execute_process(
    COMMAND ${Python3_EXECUTABLE} -c "import numpy, scipy, sympy"
    RESULT_VARIABLE LQR_PYTHON_IMPORT_RESULT
    OUTPUT_QUIET ERROR_QUIET)
  if(LQR_PYTHON_IMPORT_RESULT EQUAL 0)
    add_test(
      NAME lqr_design
      COMMAND ${Python3_EXECUTABLE}
              ${CMAKE_SOURCE_DIR}/model/test_design_lqr.py)
    add_test(
      NAME lqr_gains_check
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/model/design_lqr.py
              --config ${CMAKE_SOURCE_DIR}/config/robot.cfg --check)
  else()
    message(STATUS "LQR design tests skipped: need NumPy, SciPy and SymPy")
  endif()

  execute_process(
    COMMAND ${CMAKE_COMMAND} -E env
            "MPLCONFIGDIR=${CMAKE_BINARY_DIR}/matplotlib"
            ${Python3_EXECUTABLE} -c "import numpy, matplotlib, PIL"
    RESULT_VARIABLE VIZ_PYTHON_IMPORT_RESULT
    OUTPUT_QUIET ERROR_QUIET)
  if(VIZ_PYTHON_IMPORT_RESULT EQUAL 0)
    add_test(
      NAME comparison
      COMMAND ${Python3_EXECUTABLE} ${CMAKE_SOURCE_DIR}/viz/test_compare.py
              --sim $<TARGET_FILE:minirobi_sim>
              --config ${CMAKE_SOURCE_DIR}/config/robot.cfg)
    set_tests_properties(comparison PROPERTIES ENVIRONMENT
      "MPLBACKEND=Agg;MPLCONFIGDIR=${CMAKE_BINARY_DIR}/matplotlib")
  else()
    message(STATUS "Comparison tests skipped: need NumPy, Matplotlib, Pillow")
  endif()
endif()
