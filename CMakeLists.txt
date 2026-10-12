cmake_minimum_required(VERSION 3.20)
project(tugline VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(TUGLINE_BUILD_TESTS "Build the unit, integration, and scenario tests" ON)
option(TUGLINE_SANITIZE "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(TUGLINE_WERROR "Treat compiler warnings as errors" OFF)

if(TUGLINE_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

add_library(tugline_warnings INTERFACE)
target_compile_options(tugline_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor)
if(TUGLINE_WERROR)
  target_compile_options(tugline_warnings INTERFACE -Werror)
endif()

# Onboard vehicle software. Everything the vehicle runs lives here and talks to
# the outside world only through CAN frames and serial bytes.
add_library(tugline_core
  src/can.cpp
  src/candump.cpp
  src/serial_link.cpp
  src/map.cpp
  src/route_planner.cpp
  src/motion.cpp
  src/safety.cpp
  src/diagnostics.cpp
  src/state_machine.cpp
  src/conveyor_handshake.cpp
  src/controller.cpp
)
target_include_directories(tugline_core PUBLIC include)
target_link_libraries(tugline_core PRIVATE tugline_warnings)

# Simulator: the warehouse, the vehicle's physics, the conveyor PLC, and the
# fleet manager. Used by tests and by the tugsim command line tool.
add_library(tugline_sim
  sim/world.cpp
  sim/plant.cpp
  sim/scenario.cpp
)
target_include_directories(tugline_sim PUBLIC sim)
target_link_libraries(tugline_sim PUBLIC tugline_core PRIVATE tugline_warnings)

add_executable(tugsim sim/tugsim_main.cpp)
target_link_libraries(tugsim PRIVATE tugline_sim tugline_warnings)

add_executable(tugdump tools/tugdump_main.cpp)
target_link_libraries(tugdump PRIVATE tugline_core tugline_warnings)

if(TUGLINE_BUILD_TESTS)
  enable_testing()
  include(FetchContent)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/archive/refs/tags/v1.15.2.tar.gz
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE)
  set(gtest_force_shared_crt ON CACHE BOOL "" FORCE)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)

  add_executable(tugline_tests
    tests/test_geometry.cpp
    tests/test_can.cpp
    tests/test_serial_link.cpp
    tests/test_map.cpp
    tests/test_route_planner.cpp
    tests/test_motion.cpp
    tests/test_fields.cpp
    tests/test_estop.cpp
    tests/test_safety_monitor.cpp
    tests/test_speed_monitor.cpp
    tests/test_diagnostics.cpp
    tests/test_state_machine.cpp
    tests/test_conveyor_handshake.cpp
    tests/test_controller.cpp
    tests/test_scenarios.cpp
  )
  target_link_libraries(tugline_tests PRIVATE tugline_sim GTest::gtest_main tugline_warnings)
  target_compile_definitions(tugline_tests PRIVATE TUGLINE_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  include(GoogleTest)
  gtest_discover_tests(tugline_tests DISCOVERY_TIMEOUT 60)
endif()
