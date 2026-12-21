cmake_minimum_required(VERSION 3.25)
project(fire_sim VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# Built from source with Zig, since a packaged library uses another C++ runtime. Before our own warning flags
set(GOOGLETEST_DIR "${PROJECT_SOURCE_DIR}/.cache/googletest/googletest-1.18.0" CACHE PATH
  "GoogleTest source, from tools/fetch.py")
if(NOT EXISTS "${GOOGLETEST_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "GoogleTest is missing. Run: python3 tools/fetch.py googletest .cache/googletest")
endif()

set(BUILD_GMOCK OFF)
set(INSTALL_GTEST OFF)
include(FetchContent)
FetchContent_Declare(GTest SOURCE_DIR "${GOOGLETEST_DIR}" SYSTEM OVERRIDE_FIND_PACKAGE)
FetchContent_MakeAvailable(GTest)

#=== Libraries of the viewer ===#
option(FIRE_SIM_VIEWER "Build the viewer. Linux needs the X11 and OpenGL headers for it" ON)
if(FIRE_SIM_VIEWER)
  set(LIBRARIES "${PROJECT_SOURCE_DIR}/.cache")
  set(GLFW_DIR "${LIBRARIES}/glfw/glfw-3.4" CACHE PATH "GLFW source, from tools/fetch.py")
  set(IMGUI_DIR "${LIBRARIES}/imgui/imgui-1.91.4" CACHE PATH "Dear ImGui source, from tools/fetch.py")
  set(IMPLOT_DIR "${LIBRARIES}/implot/implot-0.17" CACHE PATH "ImPlot source, from tools/fetch.py")
  foreach(name GLFW IMGUI IMPLOT)
    if(NOT EXISTS "${${name}_DIR}")
      string(TOLOWER ${name} folder)
      message(FATAL_ERROR "${name} is missing. Run: python3 tools/fetch.py ${folder} .cache/${folder}")
    endif()
  endforeach()

  foreach(part DOCS TESTS EXAMPLES WAYLAND)
    set(GLFW_BUILD_${part} OFF)
  endforeach()
  set(GLFW_INSTALL OFF)
  set(CMAKE_POLICY_DEFAULT_CMP0077 NEW)
  add_subdirectory("${GLFW_DIR}" glfw EXCLUDE_FROM_ALL SYSTEM)

  add_library(imgui STATIC EXCLUDE_FROM_ALL
    "${IMGUI_DIR}/imgui.cpp" "${IMGUI_DIR}/imgui_draw.cpp" "${IMGUI_DIR}/imgui_tables.cpp"
    "${IMGUI_DIR}/imgui_widgets.cpp" "${IMGUI_DIR}/backends/imgui_impl_glfw.cpp"
    "${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp" "${IMPLOT_DIR}/implot.cpp" "${IMPLOT_DIR}/implot_items.cpp")
  target_include_directories(imgui SYSTEM PUBLIC "${IMGUI_DIR}" "${IMGUI_DIR}/backends" "${IMPLOT_DIR}")
  target_link_libraries(imgui PUBLIC glfw)

  if(APPLE)
    # Zig ignores -isysroot when it looks for frameworks
    execute_process(COMMAND xcrun --show-sdk-path OUTPUT_VARIABLE SDK OUTPUT_STRIP_TRAILING_WHITESPACE
      COMMAND_ERROR_IS_FATAL ANY)
    foreach(target glfw imgui)
      target_compile_options(${target} PRIVATE "-F${SDK}/System/Library/Frameworks")
    endforeach()
    target_link_options(imgui PUBLIC "-F${SDK}/System/Library/Frameworks" "-L${SDK}/usr/lib")
    target_link_libraries(imgui PUBLIC "-framework OpenGL")
  elseif(WIN32)
    target_link_libraries(imgui PUBLIC opengl32)
  endif()
endif()

add_compile_options(-Wall -Wextra -Wpedantic -Werror)

# The value of FIRE_SIM in a team's code
math(EXPR FIRE_SIM_VERSION_NUMBER
  "${PROJECT_VERSION_MAJOR} * 10000 + ${PROJECT_VERSION_MINOR} * 100 + ${PROJECT_VERSION_PATCH}")

enable_testing()
set(FIRE_MODEL_TESTS ON)
set(FIRE_LOG_TESTS ON)
set(FIRE_SYSID_TESTS ON)
set(FIRE_MPC_TESTS ON)
add_subdirectory(model)
add_subdirectory(log)
add_subdirectory(sysid)
add_subdirectory(mpc)

set(TOMLPLUSPLUS_DIR "${PROJECT_SOURCE_DIR}/.cache/tomlplusplus/tomlplusplus-3.4.0" CACHE PATH
  "toml++ source, from tools/fetch.py")
add_library(fire_config STATIC config/src/header.cpp config/src/robot.cpp config/src/sim.cpp)
target_include_directories(fire_config PUBLIC config/include)
target_include_directories(fire_config SYSTEM PRIVATE "${TOMLPLUSPLUS_DIR}/include")
target_link_libraries(fire_config PUBLIC fire_model)

add_library(fire_world STATIC world/src/world.cpp)
target_include_directories(fire_world PUBLIC world/include)
target_link_libraries(fire_world PUBLIC fire_model)

add_library(fire_sim_app STATIC app/src/build.cpp app/src/check.cpp app/src/init.cpp app/src/process.cpp
  app/src/session.cpp runtime/src/sim/link.cpp)
target_include_directories(fire_sim_app PUBLIC app/src runtime/src)
target_link_libraries(fire_sim_app PUBLIC fire_config)
if(WIN32)
  target_link_libraries(fire_sim_app PUBLIC ws2_32)
endif()
target_compile_definitions(fire_sim_app PRIVATE FIRE_SIM_VERSION_TEXT="${FIRE_SIM_VERSION_NUMBER}")

add_executable(fire_sim app/src/main.cpp)
target_link_libraries(fire_sim PRIVATE fire_sim_app)
target_compile_definitions(fire_sim PRIVATE FIRE_SIM_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  FIRE_SIM_TOML_DIR="${TOMLPLUSPLUS_DIR}")
if(FIRE_SIM_VIEWER)
  target_sources(fire_sim PRIVATE app/src/viewer/flat_scene.cpp app/src/viewer/input.cpp app/src/viewer/viewer.cpp)
  target_link_libraries(fire_sim PRIVATE imgui)
  target_compile_definitions(fire_sim PRIVATE FIRE_SIM_VIEWER FIRE_SIM_IMGUI_DIR="${IMGUI_DIR}")
endif()

add_subdirectory(tests)
