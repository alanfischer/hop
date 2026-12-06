// headless_fingerprint.cpp — a bit-identity check for changes meant to alter nothing.
//
// Runs four scenes (scenes::build_bounce, build_tumble, build_turntable, and a pile of
// spinning boxes and spheres with friction that settles and sleeps) in float, double,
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

static uint64_t fnv(uint64_t h, const void * p, size_t n) {
	auto * b = static_cast<const unsigned char *>(p);
	for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ull; }
	return h;
}

template <typename Sim> static uint64_t hash_bodies(const Sim & sim, uint64_t h) {
	for (auto & s : sim.get_solids()) {
		h = fnv(h, &s->get_position(), sizeof(s->get_position()));
		h = fnv(h, &s->get_velocity(), sizeof(s->get_velocity()));
		h = fnv(h, &s->get_orientation_quat(), sizeof(s->get_orientation_quat()));
		h = fnv(h, &s->get_angular_velocity(), sizeof(s->get_angular_velocity()));
		bool a = s->active(); h = fnv(h, &a, 1);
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
		uint64_t h = 1469598103934665603ull;
		for (int i = 0; i < ticks; ++i) {
			sim.update(dt);
			h = hash_bodies(sim, h);
		}
		printf("%-8s %-10s %-11s %-10s %016llx\n", tname, sname, spec ? "speculative" : "sweep_slide",
		       order == hop::solver_order::sequential ? "sequential" : "coloured", (unsigned long long)h);
	}
}

// A pile of spheres and boxes with friction in a small room: the stacking solver,
// shock propagation, friction rows on rotating boxes, sleeping.
template <typename T> static void build_pile(hop::simulator<T> & sim, hop::bvh_manager<T> & mgr) {
	using tr = hop::scalar_traits<T>;
	sim.set_manager(&mgr);
	scenes::scene<hop::simulator<T>> sc;
	const T r = scenes::num<T>(0.0);
	scenes::add_static_box(sim, sc, scenes::v3<T>(4, 4, 0.5), scenes::v3<T>(0, 0, -0.5), r);
	scenes::add_static_box(sim, sc, scenes::v3<T>(0.5, 4, 4), scenes::v3<T>(-4.5, 0, 3), r);
	scenes::add_static_box(sim, sc, scenes::v3<T>(0.5, 4, 4), scenes::v3<T>(4.5, 0, 3), r);
	scenes::add_static_box(sim, sc, scenes::v3<T>(4, 0.5, 4), scenes::v3<T>(0, -4.5, 3), r);
	scenes::add_static_box(sim, sc, scenes::v3<T>(4, 0.5, 4), scenes::v3<T>(0, 4.5, 3), r);
	int n = 0;
	for (int z = 0; z < 6; ++z)
		for (int y = 0; y < 6; ++y)
			for (int x = 0; x < 6; ++x, ++n) {
				auto s = std::make_shared<hop::solid<T>>();
				s->set_mass(tr::one());
				hop::material<T> m;
				m.restitution = scenes::num<T>(0.3);
				m.static_friction = scenes::num<T>(0.5);
				m.dynamic_friction = scenes::num<T>(0.4);
				s->set_material(m);
				if (n % 3 == 0) {
					const T h = scenes::num<T>(0.3);
					s->add_shape(std::make_shared<hop::shape<T>>(hop::aa_box<T>(hop::vec3<T>(-h, -h, -h), hop::vec3<T>(h, h, h))));
					s->set_inertia(scenes::v3<T>(0.06, 0.06, 0.06));
				} else {
					s->add_shape(std::make_shared<hop::shape<T>>(hop::sphere<T>(hop::vec3<T>(), scenes::num<T>(0.3))));
					if (n % 3 == 1) s->set_inertia(scenes::v3<T>(0.036, 0.036, 0.036));
				}
				s->set_position(scenes::v3<T>(-2.5 + x * 0.9 + (z % 2) * 0.1, -2.5 + y * 0.9, 1 + z * 0.9));
				s->set_velocity(scenes::v3<T>(((n * 7) % 5 - 2) * 0.3, ((n * 3) % 5 - 2) * 0.3, 0));
				sim.add_solid(s);
			}
}

template <typename T> static void all(const char * tname) {
	using S = hop::simulator<T>; using M = hop::bvh_manager<T>;
	run_scene<T>(tname, "bounce", [](S & s, M &) { scenes::build_bounce(s); }, 640);
	run_scene<T>(tname, "tumble", [](S & s, M &) { scenes::build_tumble(s); }, 640);
	run_scene<T>(tname, "turntable", [](S & s, M &) { scenes::build_turntable(s); }, 384);
	run_scene<T>(tname, "pile", [](S & s, M & m) { build_pile(s, m); }, 640);
}

int main() {
	all<float>("float");
	all<double>("double");
	all<hop::fixed16>("fixed16");
	all<hop::fixed32>("fixed32");
}
