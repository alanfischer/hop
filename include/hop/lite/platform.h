#pragma once

// hop::lite's build switches (HOP_LITE_ macros) and the types its platform hooks take.
// Part of hop/lite.h. Platform code that implements the hooks (examples/c64/fast_lite.h)
// includes this on its own, to declare them before the rest of lite.

#include <cstdint>

// Tells the compiler a body or link index stays within capacity: on the 6502 that
// lets an array of 4-byte values be read with one indexed load instead of pointer
// arithmetic per element.
#if defined(__clang__)
#define HOP_LITE_ASSUME(c) __builtin_assume(c)
#else
#define HOP_LITE_ASSUME(c) ((void)0)
#endif

// lite's steps are separate functions, which the compiler may inline into one another.
// Define HOP_LITE_PROFILE to keep each out of line, so a profiler can tell them apart.
#if defined(HOP_LITE_PROFILE)
#define HOP_LITE_STEP __attribute__((noinline))
#else
#define HOP_LITE_STEP
#endif

// Kept out of line whatever the build: work that is rare, or called from several
// places, and would only make a hot step's code bigger (on the 6502, by a lot).
#if defined(__GNUC__) || defined(__clang__)
#define HOP_LITE_COLD __attribute__((noinline))
#else
#define HOP_LITE_COLD
#endif

// Define HOP_LITE_NO_SLEEP to leave out solid::deactivate and the check for sleepers each
// update, for a program with no byte to spare for them (the C64 demo).
//
// Define HOP_LITE_NO_HITS to leave out set_hit_callback and the contacts kept for it, likewise.

namespace hop {
namespace lite {

// Platform steps. A fixed12 or fixed8 simulator can hand some of its steps to platform
// routines (on the 6502, assembly: see examples/c64), which must give exactly the
// results of the C++ they replace. Define the hook macros to their names, all four:
//
//   HOP_LITE_BIND(const simulator_arrays *)      called at the start of every update,
//                                                with where the simulator's arrays are
//   HOP_LITE_BROADPHASE(const broadphase_job *)  → uint8_t, as simulator::broadphase
//   HOP_LITE_KICK(const kick_job *)              as simulator::kick
//   HOP_LITE_REFRESH_BOUNDS(uint8_t i)           as simulator::refresh_bounds
//
// and HOP_LITE_BIND8, _BROADPHASE8, _KICK8, _REFRESH_BOUNDS8 likewise for a fixed8
// simulator (simulator_arrays8, broadphase_job8, kick_job8).
//
//
// The hooks themselves are bound in lite/simulator.h (platform_steps), which must come
// after their declarations.

// A simulator's arrays, as raw values R: int32_t for fixed12 (24 bits), int16_t for fixed8.
template <typename R> struct basic_simulator_arrays {
	R *px, *py, *pz, *vx, *vy, *vz, *ax, *ay, *az, *ex, *ey, *ez;
	R *lox, *hix, *loy, *hiy, *loz, *hiz;
	uint8_t * flags;
};
// One broadphase: body `self` sweeps along d; candidates into `out`, how many returned.
template <typename R> struct basic_broadphase_job {
	R d[3];
	uint8_t * out;
	uint8_t count, self, trigger_flag;
};
// One kick: v += a·h for every body but those flagged `skip`, adding the precomputed
// g·h when a component is exactly gravity's, and nothing when it is zero.
template <typename R> struct basic_kick_job {
	R h, gh[3], g[3];
	uint8_t count, skip;
};
using simulator_arrays = basic_simulator_arrays<int32_t>;
using broadphase_job = basic_broadphase_job<int32_t>;
using kick_job = basic_kick_job<int32_t>;
using simulator_arrays8 = basic_simulator_arrays<int16_t>;
using broadphase_job8 = basic_broadphase_job<int16_t>;
using kick_job8 = basic_kick_job<int16_t>;

} // namespace lite
} // namespace hop
