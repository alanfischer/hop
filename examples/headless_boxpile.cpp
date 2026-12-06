// headless_boxpile.cpp — a resting pile of spinning boxes, timed, for the contact solver.
//
// The scene is bench/main.cpp's setup_pile_scene: 0.4 m boxes (mass 1, inertia
// 0.027) on a 0.41 m lattice, 0.43 m between layers, on a large floor box, gravity -20,
// speculative contacts, restitution 0, sleep off so the pile keeps solving. Every box
// spins, so every contact takes the solver's rotating path, mostly as four-point
// manifolds.
//
// It settles 100 ticks of 16 ms, then times 150 more, and prints the seconds, the mean
// box height, and an FNV hash of every solid's position, velocity and angular velocity.
// The hash of a coloured run must not depend on the SIMD width (compare a build with
// -DHOP_NO_SIMD, the default SSE2 one and one with -mavx2, all with -ffp-contract=off).
//
// Usage: headless_boxpile [side] [layers] [iterations] [coloured]
//   side        boxes along each edge of a layer (default 8)
//   layers      layers in the pile (default 8)
//   iterations  solver_iterations (default 16)
//   coloured    "coloured" (or 1) solves in solver_order::coloured
// and, anywhere, a scalar flag (--float, the default, --fixed16, ...: see
// example_common.h).

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <memory>
#include "example_common.h"

using namespace hop;

static uint64_t fnv(uint64_t h, const void * p, size_t n) {
	auto * b = static_cast<const unsigned char *>(p);
	for (size_t i = 0; i < n; ++i) {
		h ^= b[i];
		h *= 1099511628211ull;
	}
	return h;
}

template <typename T, typename Q> static int run(int argc, char ** argv) {
	using tr = scalar_traits<T>;
	const int side = argc > 1 ? std::atoi(argv[1]) : 8;
	const int layers = argc > 2 ? std::atoi(argv[2]) : 8;
	const int iterations = argc > 3 ? std::atoi(argv[3]) : 16;
	const bool coloured = argc > 4 && (std::strcmp(argv[4], "coloured") == 0 || std::strcmp(argv[4], "1") == 0);

	simulator<T, Q> sim;
	bvh_manager<T, Q> bvh;
	sim.set_manager(&bvh);
	sim.set_gravity({ T {}, T {}, -tr::from_int(20) });
	auto config = sim.get_config();
	config.default_contact_mode = contact_mode::speculative;
	config.deactivate_count = 0;
	config.solver_iterations = iterations;
	config.contact_order = coloured ? solver_order::coloured : solver_order::sequential;
	sim.set_config(config);

	auto floor_solid = std::make_shared<solid<T, Q>>();
	floor_solid->set_infinite_mass();
	floor_solid->set_coefficient_of_gravity(T {});
	floor_solid->set_position({ T {}, T {}, -tr::half() });
	floor_solid->add_shape(std::make_shared<shape<T, Q>>(
	    aa_box<T>(-tr::from_int(40), -tr::from_int(40), -tr::half(), tr::from_int(40), tr::from_int(40), tr::half())));
	sim.add_solid(floor_solid);

	const T half = tr::from_milli(200);
	for (int L = 0; L < layers; ++L)
		for (int i = 0; i < side; ++i)
			for (int j = 0; j < side; ++j) {
				auto b = std::make_shared<solid<T, Q>>();
				b->set_mass(tr::one());
				b->set_inertia({ tr::from_milli(27), tr::from_milli(27), tr::from_milli(27) });
				material<T> m;
				m.restitution = T {};
				b->set_material(m);
				b->set_position({ tr::from_milli(410 * (i - side / 2)), tr::from_milli(410 * (j - side / 2)),
				                  tr::from_milli(210 + 430 * L) });
				b->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(half)));
				sim.add_solid(b);
			}

	const T dt = tr::from_milli(16);
	for (int i = 0; i < 100; ++i)
		sim.update(dt);
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < 150; ++i)
		sim.update(dt);
	const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

	uint64_t h = 1469598103934665603ull;
	double mean_z = 0;
	int boxes = 0;
	for (auto & s : sim.get_solids()) {
		h = fnv(h, &s->get_position(), sizeof(s->get_position()));
		h = fnv(h, &s->get_velocity(), sizeof(s->get_velocity()));
		h = fnv(h, &s->get_angular_velocity(), sizeof(s->get_angular_velocity()));
		if (s.get() != floor_solid.get()) {
			mean_z += ex::dbl(s->get_position().z);
			++boxes;
		}
	}
	std::printf("boxpile %dx%dx%d iters %d %s: %.4f s, mean z %.4f, hash %016llx\n", side, side, layers, iterations,
	            coloured ? "coloured" : "sequential", secs, boxes ? mean_z / boxes : 0.0,
	            static_cast<unsigned long long>(h));
	return 0;
}

int main(int argc, char ** argv) {
	const ex::scalar_pair kinds = ex::parse_scalars(argc, argv);
	return ex::with_scalars(kinds, [&](auto t, auto q) {
		return run<typename decltype(t)::type, typename decltype(q)::type>(argc, argv);
	});
}
