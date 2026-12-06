// headless_stress.cpp — headless diagnostics for the demo_stress settling scene.
// Mirrors demo_stress.cpp's setup (dissipative COR-0.5 walls) but runs without a
// window and prints stats. Friction and the speculative toggle are args.
//
// Usage: headless_stress [ticks] [room_half] [room_height] [iters] [COR]
//                        [friction] [avg_normals] [deactivate_speed]
//                        [deactivate_count] [speculative]
//
// Per sample (every 300 ticks, plus tick 1 and any KE spike) prints asleep
// count, total KE, max speed, and mean ball height. A final DONE line reports
// wall-clock time, asleep/total, final KE, mean height, and how many ticks had
// a floor breach. Used to sweep the sleep (deactivation) thresholds against
// settling cost — see the "Contact Solver, Settling & Sleep" README section.
//
// A scalar flag may appear anywhere (it is removed before the positional args
// are read): --float (default), --double, --fixed16, --fixed32, --fixed (= --fixed16).
// --coloured or --sequential, likewise anywhere, picks the solver_order (otherwise the
// simulator's default: coloured in floating point, sequential in fixed point). A
// coloured run's DONE line ends with a hash of every body's final position and
// velocity, for checking that builds of different SIMD widths agree.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <vector>
#include "example_common.h"

static float WALL_FRICTION = 0.0f;
static int ORDER = 0; // +1 --coloured, -1 --sequential, 0 the simulator's default

template <typename T> static T ff(float f) { return hop::scalar_traits<T>::from_milli((int)(f * 1000.0f)); }
// Read a scalar back as float for the stats; exact when T is float.
template <typename T> static float fl(T v) { return (float)ex::dbl(v); }

template <typename T, typename Q>
static std::shared_ptr<hop::solid<T, Q>> make_wall(hop::simulator<T, Q> & sim,
                                                hop::aa_box<T> box,
                                                hop::vec3<T> pos) {
	auto w = std::make_shared<hop::solid<T, Q>>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(T{});
	hop::material<T> w_mat;
	w_mat.restitution = hop::scalar_traits<T>::from_milli(500);  // COR 0.5, match demo_stress
	w_mat.static_friction = ff<T>(WALL_FRICTION);
	w_mat.dynamic_friction = ff<T>(WALL_FRICTION);
	w->set_material(w_mat);
	w->add_shape(std::make_shared<hop::shape<T, Q>>(box));
	w->set_position(pos);
	sim.add_solid(w);  // the bvh_manager registers it too, as static
	return w;
}

template <typename T, typename Q> static int run(int argc, char ** argv) {
	using tr = hop::scalar_traits<T>;
	int TICKS = argc > 1 ? atoi(argv[1]) : 600;
	int ROOM_HALF = argc > 2 ? atoi(argv[2]) : 6;
	int ROOM_HEIGHT = argc > 3 ? atoi(argv[3]) : 12;
	int ITERS = argc > 4 ? atoi(argv[4]) : 16;
	float COR = argc > 5 ? atof(argv[5]) : 0.75f;
	float FR  = argc > 6 ? atof(argv[6]) : 0.0f;
	int   AN  = argc > 7 ? atoi(argv[7]) : 1;
	float DS  = argc > 8 ? atof(argv[8]) : 0.2f;
	int   DC  = argc > 9 ? atoi(argv[9]) : 32;
	int   SPEC = argc > 10 ? atoi(argv[10]) : 0;
	int   PI  = argc > 11 ? atoi(argv[11]) : -1;   // NGS position iterations (-1 = leave default)
	int   SI  = argc > 12 ? atoi(argv[12]) : -1;   // shock-propagation passes (-1 = leave default)
	float MC  = argc > 13 ? atof(argv[13]) : -1.f; // micro-collision (restitution) threshold (<0 = leave default)
	WALL_FRICTION = FR;

	const float SPHERE_R = 0.28f;
	const float SPACING = SPHERE_R * 2.2f;
	const int COLS = (int)((ROOM_HALF * 2.0f) / SPACING);
	const int Z_LAYERS = (int)(ROOM_HEIGHT / SPACING);
	const int COUNT = COLS * COLS * Z_LAYERS;

	auto fi = [](int n) { return tr::from_int(n); };
	auto ff = [](float f) -> T { return ::ff<T>(f); };

	hop::simulator<T, Q> sim;
	hop::bvh_manager<T, Q> bvh;
	sim.set_manager(&bvh);
	auto config = sim.get_config();
	config.deactivate_count = DC;
	config.deactivate_speed = tr::from_milli((int)(DS*1000));
	config.solver_iterations = ITERS;
	config.average_normals = AN != 0;
	config.default_contact_mode = SPEC != 0 ? hop::contact_mode::speculative : hop::contact_mode::sweep_slide;
	if (PI >= 0) config.position_iterations = PI;
	if (SI >= 0) config.shock_iterations = SI;
	if (MC >= 0) config.micro_collision_threshold = ff(MC);
	if (ORDER != 0) config.contact_order = ORDER > 0 ? hop::solver_order::coloured : hop::solver_order::sequential;
	const bool coloured = config.contact_order == hop::solver_order::coloured;
	sim.set_config(config);

	T half = fi(ROOM_HALF), hgt = fi(ROOM_HEIGHT), thick = fi(1), zero = T{};
	T outer = half + thick;

	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(-outer, -outer, -thick), hop::vec3<T>(outer, outer, zero)), hop::vec3<T>());
	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(-outer, -outer, zero), hop::vec3<T>(outer, outer, thick)), hop::vec3<T>(zero, zero, hgt));
	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(-thick, -half, zero), hop::vec3<T>(zero, half, hgt)), hop::vec3<T>(-half, zero, zero));
	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(zero, -half, zero), hop::vec3<T>(thick, half, hgt)), hop::vec3<T>(half, zero, zero));
	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(-half, -thick, zero), hop::vec3<T>(half, zero, hgt)), hop::vec3<T>(zero, -half, zero));
	make_wall(sim, hop::aa_box<T>(hop::vec3<T>(-half, zero, zero), hop::vec3<T>(half, thick, hgt)), hop::vec3<T>(zero, half, zero));

	// Every ball is made of the same stuff, so they share one material.
	hop::material<T> ball;
	ball.combine = hop::restitution_combine::maximum;  // match demo_stress / rp3d
	ball.restitution = ff(COR);
	ball.static_friction = ff(FR);
	ball.dynamic_friction = ff(FR);

	std::vector<std::shared_ptr<hop::solid<T, Q>>> spheres;
	spheres.reserve(COUNT);
	for (int i = 0; i < COUNT; ++i) {
		auto s = std::make_shared<hop::solid<T, Q>>();
		s->set_mass(tr::one());
		s->set_material(ball);
		s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::sphere<T>(ff(SPHERE_R))));
		int layer = i / (COLS * COLS), rem = i % (COLS * COLS), col = rem % COLS, row = rem / COLS;
		float x = (col - (COLS - 1) * 0.5f) * SPACING;
		float y = (row - (COLS - 1) * 0.5f) * SPACING;
		float z = SPACING * 0.5f + layer * SPACING;
		float vx = ((i * 7 + 3) % 21 - 10) * 0.5f;
		float vy = ((i * 13 + 5) % 21 - 10) * 0.5f;
		float vz = ((i * 17 + 9) % 21 - 10) * 0.5f;
		s->set_position(hop::vec3<T>(ff(x), ff(y), ff(z)));
		s->set_velocity(hop::vec3<T>(ff(vx), ff(vy), ff(vz)));
		s->activate();
		sim.add_solid(s);
		spheres.push_back(std::move(s));
	}

	printf("scene: COUNT=%d  COLS=%d  Z_LAYERS=%d  room=%dx%dx%d  iters=%d COR=%.2f  scalar=%s\n",
	       COUNT, COLS, Z_LAYERS, ROOM_HALF*2, ROOM_HALF*2, ROOM_HEIGHT, ITERS, COR, ex::scalar_name<T, Q>());
	printf("%7s %7s %7s %12s %8s %8s %8s %8s %6s\n",
	       "tick", "active", "asleep", "KE", "maxV", "minZ", "maxZ", "E", "inj/dis");

	printf("%7s %7s %12s %8s %8s %6s\n", "tick", "asleep", "KE", "maxV", "meanZ", "");
	double prevKE = 0, prevE = 0, injPos = 0, injNeg = 0;
	int finalAsleep = 0, totalBreach = 0, finalBelow = 0; float finalKE = 0, finalMeanZ = 0, finalMinZ = 0, finalComX = 0, finalComY = 0;
	auto t0 = std::chrono::high_resolution_clock::now();
	for (int t = 1; t <= TICKS; ++t) {
		sim.update(tr::from_milli(16));

		// Cheap O(n) stats every tick so a transient is never missed between samples.
		float ke = 0, maxv = 0, maxz = -1e9f, minz = 1e9f, sumz = 0, sumx = 0, sumy = 0;
		double pe = 0;
		int below = 0, asleep = 0;
		for (auto & s : spheres) {
			auto pT = s->get_position();
			auto vT = s->get_velocity();
			struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
			float sp2 = v.x*v.x + v.y*v.y + v.z*v.z;
			ke += 0.5f * sp2;
			pe += 9.81 * p.z;
			maxv = std::max(maxv, std::sqrt(sp2));
			maxz = std::max(maxz, p.z);
			minz = std::min(minz, p.z);
			sumz += p.z; sumx += p.x; sumy += p.y;
			if (p.z < SPHERE_R - 0.05f) ++below;   // a sphere center this low has breached the floor
			if (!s->active()) ++asleep;
		}
		float comx = sumx/spheres.size(), comy = sumy/spheres.size();
		double E = ke + pe;
		if (t > 1) { double d = E - prevE; if (d > 0) injPos += d; else injNeg += d; }
		prevE = E;
		if (below > 0) ++totalBreach;

		bool spike  = t > 120 && ke > prevKE * 1.5f && ke - prevKE > 100.0f;  // the "hotspot"
		if (t % 300 == 0 || t == 1 || spike) {
			printf("%7d  %6d  KE=%9.1f maxV=%6.2f meanZ=%.3f %s\n",
			       t, asleep, ke, maxv, sumz/spheres.size(),
			       spike ? "  <-- KE SPIKE" : "");
		}
		prevKE = ke;
		finalAsleep = asleep; finalKE = ke; finalMeanZ = sumz/spheres.size();
		finalBelow = below; finalMinZ = minz;
		finalComX = comx; finalComY = comy;
	}
	auto t1 = std::chrono::high_resolution_clock::now();
	double secs = std::chrono::duration<double>(t1 - t0).count();
	printf("DONE  time=%.2fs  asleep=%d/%d  finalKE=%.2f  meanZ=%.3f  breachTicks=%d  finalBelow=%d  finalMinZ=%.3f  COM=(%+.3f,%+.3f)",
	       secs, finalAsleep, COUNT, finalKE, finalMeanZ, totalBreach, finalBelow, finalMinZ, finalComX, finalComY);
	if (coloured) {
		unsigned long long h = 1469598103934665603ull; // FNV-1a over the raw final state
		auto mix = [&h](const void * p, size_t n) {
			for (size_t k = 0; k < n; ++k) {
				h ^= static_cast<const unsigned char *>(p)[k];
				h *= 1099511628211ull;
			}
		};
		for (auto & b : spheres) {
			mix(&b->get_position(), sizeof(b->get_position()));
			mix(&b->get_velocity(), sizeof(b->get_velocity()));
		}
		printf("  state=%016llx", h);
	}
	printf("\n");
	return 0;
}

int main(int argc, char ** argv) {
	setvbuf(stdout, nullptr, _IOLBF, 0);  // line-buffer so streamed/redirected output is live
	int kept = 1;
	for (int i = 1; i < argc; ++i) {
		if (!std::strcmp(argv[i], "--coloured"))
			ORDER = 1;
		else if (!std::strcmp(argv[i], "--sequential"))
			ORDER = -1;
		else
			argv[kept++] = argv[i];
	}
	argc = kept;
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	return ex::with_scalars(kind, [&](auto tag, auto qtag) { return run<typename decltype(tag)::type, typename decltype(qtag)::type>(argc, argv); });
}
