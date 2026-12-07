# Replication wrapper (OSRR): builds the unmodified STARK tree (library, C++ examples,
# Catch2 tests, pystark bindings) plus one extra executable `stark_replication`
# that runs the upstream example scenes by name and two quantitative friction
# benchmarks (gripper stick/slip and inclined plane) with analytic references.
cmake_minimum_required(VERSION 3.18)
project(stark_replication LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../.. stark_root)

add_executable(stark_replication stark_replication.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../../examples/rb_constraint_test_scenes.cpp)
target_link_libraries(stark_replication PRIVATE stark)
target_include_directories(stark_replication PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../stark/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../examples)
target_compile_definitions(stark_replication PRIVATE
    STARK_EXAMPLES_RES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../examples/res"
    STARK_EXAMPLES_OUTPUT_DIR="${CMAKE_BINARY_DIR}/output")
