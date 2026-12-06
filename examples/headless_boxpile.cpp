// headless_boxpile.cpp — a resting pile of spinning boxes, timed, for the contact solver.
//
// The scene is scenes::build_box_pile (bench/main.cpp's setup_pile_scene) on an 80 m
// floor, gravity -20, speculative contacts, sleep off so the pile keeps solving.
//
// It settles 100 ticks of 16 ms, then times 150 more, and prints the seconds, the mean
// box height, and an FNV hash of every solid's state (scenes::hash_state).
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
#include "example_common.h"
#include "scenes.h"

using namespace hop;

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

	const auto pile = scenes::build_box_pile(sim, side, layers, 40);

	const T dt = tr::from_milli(16);
	for (int i = 0; i < 100; ++i)
		sim.update(dt);
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < 150; ++i)
		sim.update(dt);
	const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

	uint64_t h = scenes::fnv_basis;
	for (auto & s : sim.get_solids())
		h = scenes::hash_state(h, *s);
	double mean_z = 0;
	const int boxes = static_cast<int>(pile.bodies.size()) - pile.first_dynamic;
	for (int i = pile.first_dynamic; i < static_cast<int>(pile.bodies.size()); ++i)
		mean_z += ex::dbl(pile.bodies[i]->get_position().z);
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
