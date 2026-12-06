// solver_order::coloured. The contacts are solved colour by colour, and in float a
// colour's linear contacts a SIMD width at a time (hop/math/wide.h).
//
// Contacts with a rotating body are solved a manifold at a time, in SIMD lanes in float
// too (simulator::rot_normal_blocks): the box pile below is all of them.
//
// This program checks that a pile solved in coloured order behaves: nothing falls
// through the floor, it settles and sleeps, and it comes to rest about where the
// sequential order puts it. It then prints a hash of each run's final state. CMake builds
// it more than once (with SIMD, with -DHOP_NO_SIMD, with AVX2 where the machine has it)
// and requires every build to print the same: the coloured order's results do not
// depend on the SIMD width, or on whether there is any. See tests/CMakeLists.txt.

#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <hop/hop.h>

using namespace hop;

static uint64_t fnv(uint64_t h, const void * p, size_t n) {
	for (size_t i = 0; i < n; ++i) {
		h ^= static_cast<const unsigned char *>(p)[i];
		h *= 1099511628211ull;
	}
	return h;
}

struct outcome {
	double lowest = 1e9;  // the lowest sphere bottom over the run
	double mean_z = 0;    // final mean sphere height
	int asleep = 0;
	int count = 0;
	uint64_t hash = 1469598103934665603ull;
};

// A walled box of spheres, most without spin (the SIMD rows' case) and a few spinning
// boxes among them, dropped in a loose lattice.
template <typename T> static outcome run(solver_order order, contact_mode mode, int ticks) {
	using tr = scalar_traits<T>;
	auto num = [](double d) { return tr::from_milli(static_cast<int>(std::lround(d * 1000))); };
	auto vec = [&](double x, double y, double z) { return vec3<T>(num(x), num(y), num(z)); };
	simulator_config<T> config;
	config.default_contact_mode = mode;
	config.contact_order = order;
	simulator<T> sim(vec(0, 0, -10), config);
	bvh_manager<T> bvh;
	sim.set_manager(&bvh);
	auto wall = [&](vec3<T> lo, vec3<T> hi) {
		auto s = std::make_shared<solid<T>>();
		s->set_infinite_mass();
		s->set_coefficient_of_gravity(T {});
		s->add_shape(std::make_shared<shape<T>>(aa_box<T>(lo, hi)));
		sim.add_solid(s);
	};
	wall(vec(-3, -3, -1), vec(3, 3, 0));
	wall(vec(-3, -3, 0), vec(-2.5, 3, 8));
	wall(vec(2.5, -3, 0), vec(3, 3, 8));
	wall(vec(-3, -3, 0), vec(3, -2.5, 8));
	wall(vec(-3, 2.5, 0), vec(3, 3, 8));
	std::vector<std::shared_ptr<solid<T>>> balls;
	const T r = num(0.3);
	int n = 0;
	for (int z = 0; z < 6; ++z)
		for (int y = 0; y < 6; ++y)
			for (int x = 0; x < 6; ++x, ++n) {
				auto s = std::make_shared<solid<T>>();
				s->set_mass(tr::one());
				material<T> m;
				m.restitution = num(0.3);
				m.static_friction = num(0.5);
				m.dynamic_friction = num(0.4);
				s->set_material(m);
				if (n % 9 == 4) {
					s->add_shape(std::make_shared<shape<T>>(aa_box<T>(vec(-0.28, -0.28, -0.28), vec(0.28, 0.28, 0.28))));
					s->set_inertia(vec(0.05, 0.05, 0.05));
					s->set_angular_velocity(vec(1, 2, 0));
				} else {
					s->add_shape(std::make_shared<shape<T>>(sphere<T>(vec3<T> {}, r)));
				}
				s->set_position(vec(-1.9 + x * 0.76 + (z % 2) * 0.1, -1.9 + y * 0.76, 0.5 + z * 0.8));
				s->set_velocity(vec(((n * 7) % 5 - 2) * 0.4, ((n * 3) % 5 - 2) * 0.4, 0));
				sim.add_solid(s);
				if (n % 9 != 4)
					balls.push_back(s);
			}
	outcome o;
	const T dt = num(1.0 / 60);
	for (int t = 0; t < ticks; ++t) {
		sim.update(dt);
		for (auto & b : balls)
			o.lowest = std::fmin(o.lowest, static_cast<double>(tr::to_float(b->get_position().z - r)));
	}
	for (auto & s : sim.get_solids()) {
		o.hash = fnv(o.hash, &s->get_position(), sizeof(s->get_position()));
		o.hash = fnv(o.hash, &s->get_velocity(), sizeof(s->get_velocity()));
		o.hash = fnv(o.hash, &s->get_orientation_quat(), sizeof(s->get_orientation_quat()));
		o.hash = fnv(o.hash, &s->get_angular_velocity(), sizeof(s->get_angular_velocity()));
	}
	for (auto & b : balls) {
		o.mean_z += static_cast<double>(tr::to_float(b->get_position().z));
		o.asleep += b->active() ? 0 : 1;
	}
	o.mean_z /= static_cast<double>(balls.size());
	o.count = static_cast<int>(balls.size());
	return o;
}

template <typename T> static void check(const char * name, contact_mode mode, const char * mode_name) {
	const int ticks = 480;
	const outcome seq = run<T>(solver_order::sequential, mode, ticks);
	const outcome col = run<T>(solver_order::coloured, mode, ticks);
	// stderr: the order's own numbers, which differ between orders but not between builds.
	fprintf(stderr, "  %-8s %-11s sequential: mean z %.3f, %d/%d asleep; coloured: mean z %.3f, %d/%d asleep, lowest %.3f\n",
	        name, mode_name, seq.mean_z, seq.asleep, seq.count, col.mean_z, col.asleep, col.count, col.lowest);
	// Behaves: through nothing (a sliver of slop allowed), settled as far as the
	// sequential order settles it, and resting as high.
	assert(col.lowest > -0.02);
	assert(col.asleep * 10 >= seq.asleep * 9);
	assert(std::fabs(col.mean_z - seq.mean_z) < 0.05 * seq.mean_z);
	// stdout: what every build must print alike.
	printf("%s %s coloured %016llx\n", name, mode_name, static_cast<unsigned long long>(col.hash));
}

// A resting pile of spinning boxes on a floor, bench/main.cpp's pile scene made small:
// every contact is a rotating one, mostly four-point manifolds.
template <typename T> static outcome run_boxes(solver_order order, int ticks) {
	using tr = scalar_traits<T>;
	simulator_config<T> config;
	config.default_contact_mode = contact_mode::speculative;
	config.contact_order = order;
	config.deactivate_count = 0; // keep it solving
	simulator<T> sim(vec3<T>(T {}, T {}, -tr::from_int(20)), config);
	bvh_manager<T> bvh;
	sim.set_manager(&bvh);
	auto floor_solid = std::make_shared<solid<T>>();
	floor_solid->set_infinite_mass();
	floor_solid->set_coefficient_of_gravity(T {});
	floor_solid->set_position({ T {}, T {}, -tr::half() });
	floor_solid->add_shape(std::make_shared<shape<T>>(
	    aa_box<T>(-tr::from_int(10), -tr::from_int(10), -tr::half(), tr::from_int(10), tr::from_int(10), tr::half())));
	sim.add_solid(floor_solid);
	std::vector<std::shared_ptr<solid<T>>> boxes;
	const int side = 3, layers = 3;
	for (int L = 0; L < layers; ++L)
		for (int i = 0; i < side; ++i)
			for (int j = 0; j < side; ++j) {
				auto b = std::make_shared<solid<T>>();
				b->set_mass(tr::one());
				b->set_inertia({ tr::from_milli(27), tr::from_milli(27), tr::from_milli(27) });
				material<T> m;
				m.restitution = T {};
				b->set_material(m);
				b->set_position({ tr::from_milli(410 * (i - side / 2)), tr::from_milli(410 * (j - side / 2)),
				                  tr::from_milli(210 + 430 * L) });
				b->add_shape(std::make_shared<shape<T>>(aa_box<T>(tr::from_milli(200))));
				sim.add_solid(b);
				boxes.push_back(b);
			}
	outcome o;
	for (int t = 0; t < ticks; ++t) {
		sim.update(tr::from_milli(16));
		for (auto & b : boxes)
			o.lowest = std::fmin(o.lowest, static_cast<double>(tr::to_float(b->get_position().z)) - 0.2);
	}
	for (auto & s : sim.get_solids()) {
		o.hash = fnv(o.hash, &s->get_position(), sizeof(s->get_position()));
		o.hash = fnv(o.hash, &s->get_velocity(), sizeof(s->get_velocity()));
		o.hash = fnv(o.hash, &s->get_orientation_quat(), sizeof(s->get_orientation_quat()));
		o.hash = fnv(o.hash, &s->get_angular_velocity(), sizeof(s->get_angular_velocity()));
	}
	for (auto & b : boxes)
		o.mean_z += static_cast<double>(tr::to_float(b->get_position().z));
	o.mean_z /= static_cast<double>(boxes.size());
	o.count = static_cast<int>(boxes.size());
	return o;
}

template <typename T> static void check_boxes(const char * name) {
	const int ticks = 150;
	const outcome seq = run_boxes<T>(solver_order::sequential, ticks);
	const outcome col = run_boxes<T>(solver_order::coloured, ticks);
	fprintf(stderr, "  %-8s box pile    sequential: mean z %.4f; coloured: mean z %.4f, lowest bottom %.4f\n", name,
	        seq.mean_z, col.mean_z, col.lowest);
	// Stands where the sequential order stands it (within 5 mm), nothing through the floor.
	assert(col.lowest > -0.02);
	assert(std::fabs(col.mean_z - seq.mean_z) < 0.005);
	printf("%s box pile coloured %016llx\n", name, static_cast<unsigned long long>(col.hash));
}

int main() {
	fprintf(stderr, "test_coloured_solver (SIMD lanes: %d):\n", HOP_WIDE_LANES);
	check<float>("float", contact_mode::speculative, "speculative");
	check<float>("float", contact_mode::sweep_slide, "sweep_slide");
	check<double>("double", contact_mode::speculative, "speculative");
	check<fixed16>("fixed16", contact_mode::speculative, "speculative");
	check_boxes<float>("float");
	check_boxes<fixed16>("fixed16");
	fprintf(stderr, "test_coloured_solver: PASS\n");
	return 0;
}
