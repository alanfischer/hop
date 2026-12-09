#pragma once

// The bounce scene's physics, in its own translation unit (physics.cpp) so that build.sh
// can compile it with a profile of itself: profile-guided optimization, trained by
// running the same file on Linux/m68k under qemu (pgo_train.cpp). The drawing
// (bounce_amiga.cpp) only sees the bodies' poses.

#include <cstdint>

constexpr int n_bodies = 7; // build_bounce's dynamic bodies

// A body's pose in fixed8's raw units: position in 1/256 m, its rotation matrix
// column-major (data[row + 3 col]) in 1/256.
struct pose {
	int16_t p[3];
	int16_t r[9];
};

void physics_init();             // builds the scene
void physics_tick();             // one tick of 5/256 s, fixed8's nearest to 20 ms
void physics_poses(pose * out);  // the dynamic bodies', in build_bounce's order
uint64_t physics_hash();         // m68k_bench's hash of every body's position and orientation
