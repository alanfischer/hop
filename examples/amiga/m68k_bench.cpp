// m68k_bench.cpp — the bounce scene (scenes::build_bounce) on the full simulator, for
// a 68020: run under qemu-m68k to check it against the host, or under emu to count
// cycles. tick_mark and stop_mark are hooks emu watches: they bracket every update.
//
// Usage: m68k_bench [ticks=64] [tick_ms=16] [f16r|f16t|f8r|f8t|flr|flt]
//   f16r fixed16 with rotation, f16t fixed16 with the bodies' inertia cleared
//   (translation only), f8r/f8t the same in fixed8 (positions and rotation both),
//   flr/flt the same in float.
//
// Prints a hash of every body's position and orientation, each scalar's raw value
// taken little-endian, so a big-endian 68k run and a PC run of the same build agree.
// DUMP=1 also prints each body's raw position, velocity and orientation matrix.

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "scenes.h"

extern "C" __attribute__((noinline)) void tick_mark(int i) { asm volatile("" ::"r"(i) : "memory"); }
extern "C" __attribute__((noinline)) void stop_mark() { asm volatile("" ::: "memory"); }

namespace {

// Each s-byte scalar (s = 2 or 4) of the n bytes at p, little-endian.
uint64_t words(uint64_t h, const void * p, size_t n, size_t s) {
	for (size_t i = 0; i < n; i += s) {
		uint32_t w;
		if (s == 2) {
			uint16_t x;
			memcpy(&x, static_cast<const char *>(p) + i, 2);
			w = x;
		} else
			memcpy(&w, static_cast<const char *>(p) + i, 4);
		unsigned char b[4] = { (unsigned char)w, (unsigned char)(w >> 8), (unsigned char)(w >> 16), (unsigned char)(w >> 24) };
		h = scenes::fnv(h, b, s);
	}
	return h;
}

template <typename T> uint64_t hash(scenes::scene<hop::simulator<T>> & sc) {
	uint64_t h = scenes::fnv_basis;
	for (auto & b : sc.bodies) {
		auto p = b->get_position();
		auto q = b->get_orientation();
		h = words(h, &p, sizeof p, sizeof(T));
		h = words(h, &q, sizeof q, sizeof(T));
	}
	return h;
}

template <typename T> void run(int ticks, int ms, bool rot) {
	hop::simulator<T> sim;
	auto sc = scenes::build_bounce(sim);
	if (!rot)
		for (size_t i = sc.first_dynamic; i < sc.bodies.size(); ++i) sc.bodies[i]->set_inertia(hop::vec3<T> {});
	auto dt = hop::scalar_traits<T>::from_milli(ms);
	tick_mark(-1);
	for (int i = 0; i < ticks; ++i) {
		sim.update(dt);
		tick_mark(i);
	}
	stop_mark();
	printf("hash %016llx\n", (unsigned long long)hash(sc));
	if constexpr (sizeof(T) == 4) // the dump reads 4-byte scalars
		if (getenv("DUMP"))
			for (auto & b : sc.bodies) {
				auto p = b->get_position();
				auto v = b->get_velocity();
				auto q = b->get_orientation();
				int32_t w[15];
				static_assert(sizeof p == 12 && sizeof v == 12 && sizeof q == 36, "4-byte scalars");
				memcpy(w, &p, 12);
				memcpy(w + 3, &v, 12);
				memcpy(w + 6, &q, 36);
				for (int k = 0; k < 15; ++k) printf("%d ", (int)w[k]);
				printf("\n");
			}
}

} // namespace

int main(int argc, char ** argv) {
	int ticks = argc > 1 ? atoi(argv[1]) : 64;
	int ms = argc > 2 ? atoi(argv[2]) : 16;
	const char * which = argc > 3 ? argv[3] : "f16r";
	if (!strcmp(which, "f16r")) run<hop::fixed16>(ticks, ms, true);
	else if (!strcmp(which, "f16t")) run<hop::fixed16>(ticks, ms, false);
	else if (!strcmp(which, "f8r")) run<hop::fixed8>(ticks, ms, true);
	else if (!strcmp(which, "f8t")) run<hop::fixed8>(ticks, ms, false);
	else if (!strcmp(which, "flr")) run<float>(ticks, ms, true);
	else if (!strcmp(which, "flt")) run<float>(ticks, ms, false);
	else {
		fprintf(stderr, "unknown scene variant %s\n", which);
		return 1;
	}
	return 0;
}
