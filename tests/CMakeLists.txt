find_package(Python3 REQUIRED COMPONENTS Interpreter)

set(DOCTEST_INCLUDE_DIR "" CACHE PATH "Folder containing doctest/doctest.h. Found by itself in the dev shell")
set(PROS_TEMPLATE "${PROJECT_SOURCE_DIR}/.cache/pros" CACHE PATH "Unpacked PROS kernel template, from tools/fetch.py")
set(ZIG "zig" CACHE STRING "Zig program for the tests that call it directly")

if(NOT DOCTEST_INCLUDE_DIR)
  find_package(doctest REQUIRED)
  get_target_property(DOCTEST_INCLUDE_DIR doctest::doctest INTERFACE_INCLUDE_DIRECTORIES)
endif()

add_executable(unit_tests
  unit/main.cpp
  unit/build_test.cpp
  unit/header_test.cpp
  unit/init_test.cpp
  unit/motor_test.cpp
  unit/robot_test.cpp
  unit/script_test.cpp
  unit/sensors_test.cpp
  unit/sim_test.cpp
  unit/world_test.cpp
  ${PROJECT_SOURCE_DIR}/runtime/src/sim/motor.cpp
  ${PROJECT_SOURCE_DIR}/runtime/src/sim/script.cpp
  ${PROJECT_SOURCE_DIR}/runtime/src/sim/sensors.cpp
)
target_include_directories(unit_tests PRIVATE ${PROJECT_SOURCE_DIR}/runtime/src)
target_compile_definitions(unit_tests PRIVATE FIRE_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
target_include_directories(unit_tests SYSTEM PRIVATE ${DOCTEST_INCLUDE_DIR})
target_link_libraries(unit_tests PRIVATE fire_sim_app fire_config fire_world fire_model)

# The header test includes what robot-header writes
set(HEADER_PROJECT "${CMAKE_CURRENT_BINARY_DIR}/header_project")
file(MAKE_DIRECTORY "${HEADER_PROJECT}/include")
add_custom_command(OUTPUT "${HEADER_PROJECT}/include/fire_robot.hpp"
  COMMAND fire_sim robot-header --project "${HEADER_PROJECT}" --robot "${CMAKE_CURRENT_SOURCE_DIR}/robots/sensors.toml"
  DEPENDS fire_sim robots/sensors.toml)
target_sources(unit_tests PRIVATE "${HEADER_PROJECT}/include/fire_robot.hpp")
target_include_directories(unit_tests PRIVATE "${HEADER_PROJECT}/include")

add_test(NAME unit COMMAND unit_tests)
add_test(NAME toolchain
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/toolchain/run.py ${ZIG} ${CMAKE_CURRENT_BINARY_DIR}/toolchain)
add_test(NAME programs
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/run_programs.py $<TARGET_FILE:fire_sim> ${PROS_TEMPLATE}
          ${CMAKE_CURRENT_BINARY_DIR}/programs)
add_test(NAME symbols
  COMMAND Python3::Interpreter ${PROJECT_SOURCE_DIR}/tools/check_symbols.py ${ZIG} ${PROS_TEMPLATE}/include
          ${CMAKE_CURRENT_BINARY_DIR}/programs/template/.fire_sim/native)

# Steers the template's program the way the viewer does
add_executable(session_test session_test.cpp)
target_link_libraries(session_test PRIVATE fire_sim_app)
target_compile_definitions(session_test PRIVATE FIRE_TEST_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
add_test(NAME session COMMAND session_test ${CMAKE_CURRENT_BINARY_DIR}/programs/template/.fire_sim/native
  ${CMAKE_CURRENT_BINARY_DIR}/programs)
set_tests_properties(session PROPERTIES FIXTURES_REQUIRED built_template)

# The mouse and keyboard, without a window
if(FIRE_SIM_VIEWER)
  add_executable(viewer_test viewer_test.cpp ${PROJECT_SOURCE_DIR}/app/src/viewer/flat_scene.cpp
    ${PROJECT_SOURCE_DIR}/app/src/viewer/input.cpp)
  target_link_libraries(viewer_test PRIVATE fire_sim_app imgui)
  add_test(NAME viewer COMMAND viewer_test)
endif()

# The symbol check links the objects the template build left behind
set_tests_properties(programs PROPERTIES FIXTURES_SETUP built_template)
set_tests_properties(symbols PROPERTIES FIXTURES_REQUIRED built_template)
