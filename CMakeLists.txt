cmake_minimum_required(VERSION 3.14)
project(hop LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Header-only interface library
add_library(hop INTERFACE)
target_include_directories(hop INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)

# Tests
option(HOP_BUILD_TESTS "Build hop tests" ON)
if(HOP_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# Examples
option(HOP_BUILD_EXAMPLES "Build example programs" OFF)

# Each example compiles a simulator for every position/rotation scalar pairing it can
# run (see examples/example_common.h): float, fixed16 and fixed8 by default (9
# pairings); ON adds double, fixed12 and fixed32 (36), at about four times the build.
option(HOP_EXAMPLES_ALL_SCALARS "Build the examples with every scalar type" OFF)

if(HOP_BUILD_EXAMPLES)
    find_package(raylib REQUIRED)
    if(HOP_EXAMPLES_ALL_SCALARS)
        add_compile_definitions(HOP_EXAMPLES_ALL_SCALARS)
    endif()
    # A simulator per scalar pairing overflows MSVC's default section limit.
    if(MSVC)
        add_compile_options(/bigobj)
    endif()
    add_executable(demo_bounce examples/demo_bounce.cpp)
    target_link_libraries(demo_bounce PRIVATE hop raylib)
    add_executable(demo_stress examples/demo_stress.cpp)
    target_link_libraries(demo_stress PRIVATE hop raylib)

    add_executable(demo_settling examples/demo_settling.cpp)
    target_link_libraries(demo_settling PRIVATE hop raylib)

    add_executable(demo_pile examples/demo_pile.cpp)
    target_link_libraries(demo_pile PRIVATE hop raylib)

    add_executable(demo_static_rotation examples/demo_static_rotation.cpp)
    target_link_libraries(demo_static_rotation PRIVATE hop raylib)

    add_executable(demo_rotating_platform examples/demo_rotating_platform.cpp)
    target_link_libraries(demo_rotating_platform PRIVATE hop raylib)

    # Bouncing blocks counting digits of pi; --headless runs the tables.
    add_executable(demo_pi_blocks examples/demo_pi_blocks.cpp)
    target_link_libraries(demo_pi_blocks PRIVATE hop raylib)

    # Opens a window by default; --headless runs the acceptance tables.
    add_executable(demo_ragdoll examples/demo_ragdoll.cpp)
    target_link_libraries(demo_ragdoll PRIVATE hop raylib)

    # Gibs on a BSP hull vs an aa_box floor. The GoldSrc traceable it needs is copied
    # into examples/bsp from hop-godot — see the README there.
    add_executable(demo_gib_floor examples/demo_gib_floor.cpp)
    target_link_libraries(demo_gib_floor PRIVATE hop raylib)
    target_include_directories(demo_gib_floor PRIVATE examples)

    # Window-less diagnostics harnesses; no raylib.
    add_executable(headless_micro examples/headless_micro.cpp)
    target_link_libraries(headless_micro PRIVATE hop)
    add_executable(headless_stress examples/headless_stress.cpp)
    target_link_libraries(headless_stress PRIVATE hop)
    # A resting pile of spinning boxes, timed: the contact solver's rotating path.
    add_executable(headless_boxpile examples/headless_boxpile.cpp)
    target_link_libraries(headless_boxpile PRIVATE hop)
    # Every position/rotation scalar pairing against double (simulator<T, Q>).
    add_executable(headless_scalars examples/headless_scalars.cpp)
    target_link_libraries(headless_scalars PRIVATE hop)
    # Hashes every body every tick across scenes, scalars and contact modes: diff two
    # builds' output to show a refactor changed nothing (see the file's header).
    add_executable(headless_fingerprint examples/headless_fingerprint.cpp)
    target_link_libraries(headless_fingerprint PRIVATE hop)
endif()

# ReactPhysics3D port of demo_bounce — side-by-side performance comparison.
# Fetches ReactPhysics3D from GitHub at configure time.
option(HOP_BUILD_RP3D_DEMO "Build ReactPhysics3D port of demo_bounce" OFF)
if(HOP_BUILD_RP3D_DEMO)
    find_package(raylib REQUIRED)
    include(FetchContent)
    FetchContent_Declare(
        reactphysics3d
        GIT_REPOSITORY https://github.com/DanielChappuis/reactphysics3d.git
        GIT_TAG        v0.10.2
    )
    FetchContent_MakeAvailable(reactphysics3d)
    add_executable(demo_bounce_rp3d examples/demo_bounce_rp3d.cpp)
    target_link_libraries(demo_bounce_rp3d PRIVATE reactphysics3d raylib)
    add_executable(demo_stress_rp3d examples/demo_stress_rp3d.cpp)
    target_link_libraries(demo_stress_rp3d PRIVATE reactphysics3d raylib)
endif()

# Benchmarks — informational, not part of ctest.
option(HOP_BUILD_BENCHMARKS "Build hop benchmarks" OFF)
if(HOP_BUILD_BENCHMARKS)
    add_executable(hop_bench bench/main.cpp)
    target_link_libraries(hop_bench PRIVATE hop)
    target_compile_options(hop_bench PRIVATE -O2)
endif()

# WebAssembly bindings (build with emcmake)
option(HOP_BUILD_WEB "Build WebAssembly bindings" OFF)
if(HOP_BUILD_WEB)
    add_executable(hop_web web/hop_bindings.cpp)
    target_link_libraries(hop_web PRIVATE hop)
    set_target_properties(hop_web PROPERTIES
        OUTPUT_NAME "hop"
        SUFFIX ".js"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/web"
    )
    target_compile_options(hop_web PRIVATE -O2)
    target_link_options(hop_web PRIVATE
        --bind
        -sWASM=1
        -sALLOW_MEMORY_GROWTH=1
        -sMODULARIZE=1
        -sEXPORT_NAME=createHopModule
        -sENVIRONMENT=web
        -O2
    )
endif()
