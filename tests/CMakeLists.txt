# Tests rely on assert() — keep it live regardless of CMAKE_BUILD_TYPE.
add_compile_options(-UNDEBUG)

# On MSVC a failed assert() opens a dialog that hangs CI; report to stderr instead.
if(MSVC)
    add_compile_options("/FI${CMAKE_CURRENT_SOURCE_DIR}/msvc_report_to_stderr.h")
endif()

# Opt-in UndefinedBehaviorSanitizer for the test build. The fixed-point types do
# signed shift/overflow-prone bit math; a negative `<< bits` shipped undetected
# because the suite ran without UBSan. Build with -DHOP_UBSAN=ON to catch that
# class (CI runs a dedicated UBSan job — see .github/workflows).
option(HOP_UBSAN "Build tests with UndefinedBehaviorSanitizer" OFF)
if(HOP_UBSAN)
    add_compile_options(-fsanitize=undefined -fno-sanitize-recover=undefined)
    add_link_options(-fsanitize=undefined)
endif()

# Opt-in AddressSanitizer, for the memory errors assert() can't see: a constraint that
# outlived its last owner left its solids a dangling pointer, and only crashed the
# WebAssembly build. CI runs it in the same job as UBSan.
option(HOP_ASAN "Build tests with AddressSanitizer" OFF)
if(HOP_ASAN)
    add_compile_options(-fsanitize=address -fno-omit-frame-pointer)
    add_link_options(-fsanitize=address)
endif()

add_executable(test_fixed16 test_fixed16.cpp)
target_link_libraries(test_fixed16 PRIVATE hop)
add_test(NAME test_fixed16 COMMAND test_fixed16)

add_executable(test_fixed8 test_fixed8.cpp)
target_link_libraries(test_fixed8 PRIVATE hop)
add_test(NAME test_fixed8 COMMAND test_fixed8)
add_executable(test_fixed12 test_fixed12.cpp)
target_link_libraries(test_fixed12 PRIVATE hop)
add_test(NAME test_fixed12 COMMAND test_fixed12)

# fixed12 with a platform multiply plugged in through HOP_FIXED12_MUL_RAW: the C64
# example's table multiply (whose 6502 assembly twin it checks on the simulator). The
# fixed12 suite must pass unchanged on it, and it must match mul_raw bit for bit.
add_executable(test_fixed12_hooked test_fixed12_hooked.cpp)
target_link_libraries(test_fixed12_hooked PRIVATE hop)
add_test(NAME test_fixed12_hooked COMMAND test_fixed12_hooked)
add_executable(test_fast_fixed12 ${CMAKE_SOURCE_DIR}/examples/c64/test_fast_fixed12.cpp)
target_link_libraries(test_fast_fixed12 PRIVATE hop)
add_test(NAME test_fast_fixed12 COMMAND test_fast_fixed12)

add_executable(test_lite test_lite.cpp)
target_link_libraries(test_lite PRIVATE hop)
add_test(NAME test_lite COMMAND test_lite)

add_executable(test_learned test_learned.cpp)
target_link_libraries(test_learned PRIVATE hop)
add_test(NAME test_learned COMMAND test_learned)

add_executable(test_lite_swap test_lite_swap.cpp)
target_link_libraries(test_lite_swap PRIVATE hop)
add_test(NAME test_lite_swap COMMAND test_lite_swap)

# The web playground's world, natively, on both engines.
add_executable(test_playground test_playground.cpp)
target_link_libraries(test_playground PRIVATE hop)
target_include_directories(test_playground PRIVATE ../examples)
add_test(NAME test_playground COMMAND test_playground)

add_executable(test_fixed32 test_fixed32.cpp)
target_link_libraries(test_fixed32 PRIVATE hop)
add_test(NAME test_fixed32 COMMAND test_fixed32)

# fixed32 without __int128 (the fallback for compilers that lack it): its helpers
# against __int128, and the whole fixed32 suite run through them.
add_executable(test_fixed32_portable test_fixed32_portable.cpp)
target_link_libraries(test_fixed32_portable PRIVATE hop)
add_test(NAME test_fixed32_portable COMMAND test_fixed32_portable)
add_executable(test_fixed32_on_fallback test_fixed32.cpp)
target_link_libraries(test_fixed32_on_fallback PRIVATE hop)
target_compile_definitions(test_fixed32_on_fallback PRIVATE HOP_FIXED32_PORTABLE)
add_test(NAME test_fixed32_on_fallback COMMAND test_fixed32_on_fallback)

add_executable(test_vec3 test_vec3.cpp)
target_link_libraries(test_vec3 PRIVATE hop)
add_test(NAME test_vec3 COMMAND test_vec3)

add_executable(test_intersect test_intersect.cpp)
target_link_libraries(test_intersect PRIVATE hop)
add_test(NAME test_intersect COMMAND test_intersect)

add_executable(test_simulator test_simulator.cpp)
target_link_libraries(test_simulator PRIVATE hop)
add_test(NAME test_simulator COMMAND test_simulator)

# Contact manifolds, compiled twice: once at the shipping max_manifold_points and once
# at 1. The parity build is the proof that the storage change is pure plumbing — at one
# point per partner the engine has to behave exactly as it does with no manifolds at all.
add_executable(test_manifold test_manifold.cpp)
target_link_libraries(test_manifold PRIVATE hop)
add_test(NAME test_manifold COMMAND test_manifold)

add_executable(test_manifold_single test_manifold.cpp)
target_link_libraries(test_manifold_single PRIVATE hop)
target_compile_definitions(test_manifold_single PRIVATE HOP_MAX_MANIFOLD_POINTS=1)
add_test(NAME test_manifold_single COMMAND test_manifold_single)

add_executable(test_trace_query test_trace_query.cpp)
target_link_libraries(test_trace_query PRIVATE hop)
add_test(NAME test_trace_query COMMAND test_trace_query)

add_executable(test_collision test_collision.cpp)
target_link_libraries(test_collision PRIVATE hop)
add_test(NAME test_collision COMMAND test_collision)

add_executable(test_gjk test_gjk.cpp)
target_link_libraries(test_gjk PRIVATE hop)
add_test(NAME test_gjk COMMAND test_gjk)

add_executable(test_bvh test_bvh.cpp)
target_link_libraries(test_bvh PRIVATE hop)
add_test(NAME test_bvh COMMAND test_bvh)

add_executable(test_support test_support.cpp)
target_link_libraries(test_support PRIVATE hop)
add_test(NAME test_support COMMAND test_support)

add_executable(test_compound test_compound.cpp)
target_link_libraries(test_compound PRIVATE hop)
add_test(NAME test_compound COMMAND test_compound)

add_executable(test_mat3 test_mat3.cpp)
target_link_libraries(test_mat3 PRIVATE hop)
add_test(NAME test_mat3 COMMAND test_mat3)

add_executable(test_quat test_quat.cpp)
target_link_libraries(test_quat PRIVATE hop)
add_test(NAME test_quat COMMAND test_quat)

add_executable(test_shape_traceable_ownership test_shape_traceable_ownership.cpp)
target_link_libraries(test_shape_traceable_ownership PRIVATE hop)
add_test(NAME test_shape_traceable_ownership COMMAND test_shape_traceable_ownership)

add_executable(test_oriented_queries test_oriented_queries.cpp)
target_link_libraries(test_oriented_queries PRIVATE hop)
add_test(NAME test_oriented_queries COMMAND test_oriented_queries)

# A spinning body must not invent energy, in a vacuum or landing on a floor.
add_executable(test_gib_spin test_gib_spin.cpp)
target_link_libraries(test_gib_spin PRIVATE hop)
add_test(NAME test_gib_spin COMMAND test_gib_spin)

add_executable(test_thin_landing test_thin_landing.cpp)
target_link_libraries(test_thin_landing PRIVATE hop)
add_test(NAME test_thin_landing COMMAND test_thin_landing)

add_executable(test_alloc test_alloc.cpp)
target_link_libraries(test_alloc PRIVATE hop)
add_test(NAME test_alloc COMMAND test_alloc)

add_executable(test_trimesh_traceable test_trimesh_traceable.cpp)
target_link_libraries(test_trimesh_traceable PRIVATE hop)
add_test(NAME test_trimesh_traceable COMMAND test_trimesh_traceable)

add_executable(test_heightfield_traceable test_heightfield_traceable.cpp)
target_link_libraries(test_heightfield_traceable PRIVATE hop)
add_test(NAME test_heightfield_traceable COMMAND test_heightfield_traceable)

add_executable(test_simple_traceable test_simple_traceable.cpp)
target_link_libraries(test_simple_traceable PRIVATE hop)
add_test(NAME test_simple_traceable COMMAND test_simple_traceable)

add_executable(test_mesh_sweeps test_mesh_sweeps.cpp)
target_link_libraries(test_mesh_sweeps PRIVATE hop)
add_test(NAME test_mesh_sweeps COMMAND test_mesh_sweeps)

# simulator<T, Q>: positions in T, orientations in Q, and the mixed arithmetic between them.
add_executable(test_mixed_scalar test_mixed_scalar.cpp)
target_link_libraries(test_mixed_scalar PRIVATE hop)
# It instantiates every class for ten pairings: past MSVC's default section limit.
if(MSVC)
    target_compile_options(test_mixed_scalar PRIVATE /bigobj)
endif()
add_test(NAME test_mixed_scalar COMMAND test_mixed_scalar)

# solver_order::coloured, built more than once: with the target's SIMD (SSE2 lanes on
# x86-64), without any (HOP_NO_SIMD), and with AVX2's eight lanes where this machine can
# run them. Each build checks that the coloured order behaves, and the test requires
# every build to print the same state hashes: the coloured order's results must not
# depend on the SIMD width. That holds only while the compiler does not fuse multiplies
# and adds into FMAs, so these builds forbid it.
if(MSVC)
    set(HOP_NO_FMA_FLAG "")
    set(HOP_AVX2_FLAG /arch:AVX2)
else()
    set(HOP_NO_FMA_FLAG -ffp-contract=off)
    set(HOP_AVX2_FLAG -mavx2)
endif()
include(CheckCXXSourceRuns)
set(CMAKE_REQUIRED_FLAGS ${HOP_AVX2_FLAG})
check_cxx_source_runs([=[
#include <immintrin.h>
int main() {
    volatile float in = 2.0f;
    int off[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
    float f = in;
    __m256 v = _mm256_i32gather_ps(&f, _mm256_loadu_si256((const __m256i *)off), 1);
    float out[8];
    _mm256_storeu_ps(out, _mm256_add_ps(v, v));
    return out[7] == 4.0f ? 0 : 1;
}
]=] HOP_CAN_RUN_AVX2)
unset(CMAKE_REQUIRED_FLAGS)

set(hop_coloured_builds test_coloured_solver test_coloured_solver_no_simd)
add_executable(test_coloured_solver test_coloured_solver.cpp)
add_executable(test_coloured_solver_no_simd test_coloured_solver.cpp)
target_compile_definitions(test_coloured_solver_no_simd PRIVATE HOP_NO_SIMD)
if(HOP_CAN_RUN_AVX2)
    add_executable(test_coloured_solver_avx2 test_coloured_solver.cpp)
    target_compile_options(test_coloured_solver_avx2 PRIVATE ${HOP_AVX2_FLAG})
    list(APPEND hop_coloured_builds test_coloured_solver_avx2)
endif()
set(hop_coloured_programs "")
foreach(build IN LISTS hop_coloured_builds)
    target_link_libraries(${build} PRIVATE hop)
    target_compile_options(${build} PRIVATE ${HOP_NO_FMA_FLAG})
    list(APPEND hop_coloured_programs $<TARGET_FILE:${build}>)
endforeach()
string(REPLACE ";" "|" hop_coloured_programs "${hop_coloured_programs}")
add_test(NAME test_coloured_solver
         COMMAND ${CMAKE_COMMAND} "-DPROGRAMS=${hop_coloured_programs}"
                 -P ${CMAKE_CURRENT_SOURCE_DIR}/same_output.cmake)
