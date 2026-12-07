// headless_fingerprint.cpp — a bit-identity check for changes meant to alter nothing.
//
// Runs four scenes (scenes::build_bounce, build_tumble, build_turntable and
// build_mixed_pile, a pile of boxes and spheres with friction that settles and sleeps:
// demo_scenes shows all four) in float, double,
// fixed16 and fixed32, each in both contact modes and both solver orders, and hashes
// every body's raw position, velocity, orientation, angular velocity and sleep state
// after every tick. Two builds that print the same 64 lines simulated the same thing
// bit for bit; a change in solve order shows up in every scene where two contacts share
// a body.
//
// The coloured lines must also match between a build with SIMD and one without
// (-DHOP_NO_SIMD), or with a different width (-mavx2): see solver_order::coloured.
//
// Usage: build it before and after a change, and diff the outputs.
//   headless_fingerprint > before.txt   ...change...   headless_fingerprint | diff - before.txt
//
// The hashes depend on the compiler and its flags (FMA contraction above all), so compare
// two builds made the same way, not against a stored value.
#include <cstdint>
#include <cstdio>
#include <hop/bvh_manager.h>
#include "scenes.h"

template <typename Sim> static uint64_t hash_bodies(const Sim & sim, uint64_t h) {
	for (auto & s : sim.get_solids()) {
		h = scenes::hash_state(h, *s);
		bool a = s->active(); h = scenes::fnv(h, &a, 1);
	}
	return h;
}

template <typename T> static void set_mode(hop::simulator<T> & sim, bool spec, hop::solver_order order) {
	auto c = sim.get_config();
	c.default_contact_mode = spec ? hop::contact_mode::speculative : hop::contact_mode::sweep_slide;
	c.contact_order = order;
	sim.set_config(c);
}

template <typename T, typename Build>
static void run_scene(const char * tname, const char * sname, Build build, int ticks) {
	for (int run = 0; run < 4; ++run) {
		const bool spec = run & 1;
		const auto order = run < 2 ? hop::solver_order::sequential : hop::solver_order::coloured;
		hop::bvh_manager<T> mgr;
		hop::simulator<T> sim;
		set_mode(sim, spec, order);
		build(sim, mgr);
		const T dt = scenes::num<T>(1.0 / 64);
		uint64_t h = scenes::fnv_basis;
		for (int i = 0; i < ticks; ++i) {
			sim.update(dt);
			h = hash_bodies(sim, h);
		}
		printf("%-8s %-10s %-11s %-10s %016llx\n", tname, sname, spec ? "speculative" : "sweep_slide",
		       order == hop::solver_order::sequential ? "sequential" : "coloured", (unsigned long long)h);
	}
}

template <typename T> static void all(const char * tname) {
	using S = hop::simulator<T>; using M = hop::bvh_manager<T>;
	run_scene<T>(tname, "bounce", [](S & s, M &) { scenes::build_bounce(s); }, 640);
	run_scene<T>(tname, "tumble", [](S & s, M &) { scenes::build_tumble(s); }, 640);
	run_scene<T>(tname, "turntable", [](S & s, M &) { scenes::build_turntable(s); }, 384);
	run_scene<T>(tname, "pile", [](S & s, M & m) { s.set_manager(&m); scenes::build_mixed_pile(s); }, 640);
}

int main() {
	all<float>("float");
	all<double>("double");
	all<hop::fixed16>("fixed16");
	all<hop::fixed32>("fixed32");
}
