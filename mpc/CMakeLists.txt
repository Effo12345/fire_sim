cmake_minimum_required(VERSION 3.25)
project(fire_mpc LANGUAGES CXX)

# Header-only. No I/O, threads, exceptions or allocation: this also builds for the V5 brain
if(NOT TARGET fire_model)
  add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../model ${CMAKE_CURRENT_BINARY_DIR}/model)
endif()

add_library(fire_mpc INTERFACE)
target_include_directories(fire_mpc INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(fire_mpc INTERFACE fire_model)
target_compile_features(fire_mpc INTERFACE cxx_std_20)

option(FIRE_MPC_TESTS "Build the MPC tests (needs GoogleTest)" ${PROJECT_IS_TOP_LEVEL})
if(FIRE_MPC_TESTS)
  enable_testing()

  # Standalone, GoogleTest comes from the source that the root build also uses
  if(PROJECT_IS_TOP_LEVEL)
    set(GOOGLETEST_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../.cache/googletest/googletest-1.18.0" CACHE PATH
      "GoogleTest source, from tools/fetch.py")
    set(BUILD_GMOCK OFF)
    set(INSTALL_GTEST OFF)
    include(FetchContent)
    FetchContent_Declare(GTest SOURCE_DIR "${GOOGLETEST_DIR}" SYSTEM OVERRIDE_FIND_PACKAGE)
    FetchContent_MakeAvailable(GTest)
  endif()
  find_package(GTest REQUIRED)
  include(GoogleTest)

  add_executable(fire_mpc_tests tests/qp_test.cpp tests/controller_test.cpp)
  target_link_libraries(fire_mpc_tests PRIVATE fire_mpc GTest::gtest_main)
  target_compile_options(fire_mpc_tests PRIVATE -Wall -Wextra -Wpedantic -Werror)
  gtest_discover_tests(fire_mpc_tests)
endif()
