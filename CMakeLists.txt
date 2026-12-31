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
    # Every demo opens a window by default; those that also have a --headless (or
    # --selftest) mode say so.
    add_executable(demo_bounce examples/demo_bounce.cpp)
    target_link_libraries(demo_bounce PRIVATE hop raylib)
    # --headless [ticks] times the same scene and prints settling stats; its options
    # sweep the solver and sleep settings (see the file's header).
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

    # A 21-box corpse dropped on a floor; --headless runs the acceptance tables.
    add_executable(demo_ragdoll examples/demo_ragdoll.cpp)
    target_link_libraries(demo_ragdoll PRIVATE hop raylib)

    # Gibs on a BSP hull vs an aa_box floor. The GoldSrc traceable it needs is copied
    # into examples/bsp from hop-godot — see the README there.
    add_executable(demo_gib_floor examples/demo_gib_floor.cpp)
    target_link_libraries(demo_gib_floor PRIVATE hop raylib)
    target_include_directories(demo_gib_floor PRIVATE examples)

    # Tiny settling / restitution / energy tests; --headless prints their numbers.
    add_executable(demo_micro examples/demo_micro.cpp)
    target_link_libraries(demo_micro PRIVATE hop raylib)
    # One ball stepped by hop and by hop::learned (a net trained on hop's steps); no window.
    # Run it with examples/learned/bounce.mlp.
    add_executable(demo_learned_bounce examples/demo_learned_bounce.cpp)
    target_link_libraries(demo_learned_bounce PRIVATE hop)
    # A resting pile of spinning boxes: the contact solver's rotating path. --headless
    # times it and prints a hash.
    add_executable(demo_boxpile examples/demo_boxpile.cpp)
    target_link_libraries(demo_boxpile PRIVATE hop raylib)
    # The scenes of examples/scenes.h, which the headless harnesses below measure.
    add_executable(demo_scenes examples/demo_scenes.cpp)
    target_link_libraries(demo_scenes PRIVATE hop raylib)

    # Window-less measuring harnesses; no raylib. Each compares many runs at once, so
    # there is no single run to watch: demo_scenes shows their scenes.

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

# The web playground (web/index.html), built with emcmake: web/hop_playground.js and
# .wasm. HOP_EXAMPLES_ALL_SCALARS adds every scalar to its menus, as to the examples.
option(HOP_BUILD_WEB "Build the WebAssembly playground" OFF)
if(HOP_BUILD_WEB)
    add_executable(hop_playground web/playground_bindings.cpp)
    target_link_libraries(hop_playground PRIVATE hop)
    target_include_directories(hop_playground PRIVATE examples)
    # The page asks for no hits, and keeping lite's contacts for them would double its simulator.
    target_compile_definitions(hop_playground PRIVATE HOP_LITE_NO_HITS)
    if(HOP_EXAMPLES_ALL_SCALARS)
        target_compile_definitions(hop_playground PRIVATE HOP_EXAMPLES_ALL_SCALARS)
    endif()
    set_target_properties(hop_playground PROPERTIES
        SUFFIX ".js"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/web"
    )
    target_compile_options(hop_playground PRIVATE -O2)
    target_link_options(hop_playground PRIVATE
        --bind
        -sALLOW_MEMORY_GROWTH=1
        -sMODULARIZE=1
        -sEXPORT_NAME=createPlayground
        -sENVIRONMENT=web
        -O2
    )
endif()
