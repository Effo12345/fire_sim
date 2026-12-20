cmake_minimum_required(VERSION 3.20)
project(fire_log LANGUAGES CXX)

add_library(fire_log STATIC src/log.cpp)
target_include_directories(fire_log PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fire_log PUBLIC cxx_std_20)
target_compile_options(fire_log PRIVATE -Wall -Wextra -Wpedantic -Werror)

option(FIRE_LOG_TESTS "Build the log tests (needs GoogleTest)" ${PROJECT_IS_TOP_LEVEL})
if(FIRE_LOG_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)

  add_executable(fire_log_tests tests/log_test.cpp)
  target_link_libraries(fire_log_tests PRIVATE fire_log GTest::gtest_main)
  gtest_discover_tests(fire_log_tests)
endif()
