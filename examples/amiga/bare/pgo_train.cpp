// pgo_train.cpp — runs physics.cpp on Linux/m68k (under qemu-m68k), built with
// -fprofile-generate, to write the profile build.sh compiles physics.cpp with for the
// Amiga. The ticks the demo runs: the same scene, the same tick.
//
// Usage: pgo_train [ticks=1500]   prints the hash at tick 512, as the demo's HUD does

#include <cstdio>
#include <cstdlib>

#include "physics.h"

int main(int argc, char ** argv) {
	const int ticks = argc > 1 ? atoi(argv[1]) : 1500;
	physics_init();
	for (int t = 1; t <= ticks; ++t) {
		physics_tick();
		if (t == 512) printf("hash at 512 %016llx\n", (unsigned long long)physics_hash());
	}
	return 0;
}
