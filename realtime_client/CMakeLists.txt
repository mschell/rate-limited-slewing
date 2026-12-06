cmake_minimum_required(VERSION 3.16)
project(realtime_trajectory_client LANGUAGES CXX)

option(TRAJECTORY_CLIENT_STACK_USAGE "Generate compiler stack-usage reports" OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(trajectory_client INTERFACE)
target_include_directories(trajectory_client INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

if(TRAJECTORY_CLIENT_STACK_USAGE)
    if(NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
        message(FATAL_ERROR
            "TRAJECTORY_CLIENT_STACK_USAGE requires a GCC- or Clang-compatible compiler")
    endif()
    target_compile_options(trajectory_client INTERFACE -fstack-usage -fno-inline)
endif()

add_executable(trajectory_client_demo src/main.cpp)
target_link_libraries(trajectory_client_demo PRIVATE trajectory_client)

add_executable(trajectory_client_benchmark bench/benchmark.cpp)
target_link_libraries(trajectory_client_benchmark PRIVATE trajectory_client)

enable_testing()
add_executable(trajectory_client_tests tests/trajectory_client_tests.cpp)
target_link_libraries(trajectory_client_tests PRIVATE trajectory_client)
add_test(NAME trajectory_client_tests COMMAND trajectory_client_tests)