// The bounce scene in fixed12, as a benchmark: cycles per tick on the 6502 simulator
// (llvm-mos's mos-sim), and a hash of every body's position each tick, so the 6502
// run can be compared bit for bit with a host build of this same file.
//
//   6502:  see build.sh (mos-sim-clang++ ... && mos-sim bench_6502.sim)
//   host:  c++ -std=c++17 -I../../include bench_6502.cpp -o bench && ./bench

#include <stdint.h>
#include <stdio.h>

#include "bounce_scene.h"

#if defined(__mos__)
#include <stdlib.h> // the sim target's clock() and reset_clock() count cycles
static unsigned long cycles() { return clock(); }
static void reset_cycles() { reset_clock(); }
#else
static unsigned long cycles() { return 0; }
static void reset_cycles() {}
#endif

#ifndef TICKS
#define TICKS 50
#endif
#ifndef DT_MILLI
#define DT_MILLI bounce::demo_tick_milli // the C64's step: hop's swept collision takes big ones
#endif

using T = bounce::demo_scalar;

int main() {
	static bounce::scene<T> s; // static: the 6502's stack is small
	bounce::build(s);
	auto & w = s.world;
	const T dt = T::from_milli(DT_MILLI);
	unsigned long total = 0, worst = 0;
	uint32_t run_hash = 0;
	for (int t = 0; t < TICKS; ++t) {
		reset_cycles();
		w.update(dt);
		const unsigned long c = cycles();
		total += c;
		if (c > worst)
			worst = c;
		uint32_t h = 0;
		for (int i = 0; i < w.body_count(); ++i) {
			const auto p = w.get_position(static_cast<uint8_t>(i));
			h = h * 31u + static_cast<uint32_t>(p.x.raw) * 7u + static_cast<uint32_t>(p.y.raw) * 13u + static_cast<uint32_t>(p.z.raw);
		}
		run_hash = run_hash * 17u + h;
		printf("tick %3d cycles %7lu hash %08lx\n", t, c, static_cast<unsigned long>(h));
	}
	printf("%d ticks of %d ms: mean %lu cycles, worst %lu, run hash %08lx\n", TICKS, DT_MILLI, total / TICKS, worst,
	       static_cast<unsigned long>(run_hash));
	// A PAL C64 runs 985,248 cycles a second.
	const unsigned long per_second = total / TICKS * (1000 / DT_MILLI);
	if (per_second)
		printf("%lu cycles per simulated second: %lu%% of real time on a PAL C64\n", per_second, 98524800UL / per_second);
	return 0;
}
