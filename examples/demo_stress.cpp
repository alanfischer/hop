// demo_stress.cpp — Stress test: a room packed full of bouncing spheres that fall
// and settle into a pile. Demonstrates BVH broad-phase performance under high object
// count, and the contact solver's settling and sleep.
//   Space : pause   drag / arrows : orbit   wheel / +- : zoom
//
// --headless [ticks] runs the identical scene without a window (400 ticks by default)
// and prints, every 100 ticks (and at tick 1 and any kinetic-energy spike), the
// physics time per tick, how many spheres sleep, total kinetic energy, the fastest
// sphere and the mean sphere height. A final DONE line reports wall-clock time,
// asleep/total, final KE, mean height, and how many ticks had a sphere through the
// floor; a coloured run's DONE line ends with a hash of every sphere's final position
// and velocity, for checking that builds of different SIMD widths agree. Drive it with
// scripts/profile_stress.sh for a self-time function breakdown.
//
// Every option below applies in both modes, so the scene a sweep measures is the one
// the window shows. Each one not given leaves the demo's own setting, and the
// simulator's defaults for the solver settings:
//   --room N           room half-width, m (6)
//   --height N         room height, m (12)
//   --cor X            sphere restitution (0.6); contacts take the higher of the two
//   --wall-cor X       wall restitution (0.6)
//   --friction X       static and dynamic friction, spheres and walls (0.5)
//   --no-roll          spheres get no moment of inertia, so they slide and never turn
//   --sweep-slide      contact_mode::sweep_slide instead of speculative
//   --iters N          solver_iterations
//   --pos-iters N      position_iterations (NGS position passes)
//   --shock-iters N    shock_iterations
//   --avg-normals 0|1  average_normals
//   --sleep-speed X    deactivate_speed, m/s
//   --sleep-ticks N    deactivate_count (a huge number turns sleep off)
//   --micro X          micro_collision_threshold, m/s
//   --coloured, --sequential   solver_order
// and a scalar flag: --float (default), --double, --fixed16, --fixed32, or --fixed
// (= --fixed16). See example_common.h.
//
// The 6,859 non-rotating spheres the README's solver-order table times, sleep off:
//   ./demo_stress --headless 150 --iters 64 --cor 0.75 --wall-cor 0.5 --friction 0.4
//                 --no-roll --sleep-speed 0 --sleep-ticks 1000000 --coloured
// (one command line). Leave out --headless and the tick count to watch the same run.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <string>
#include <vector>
#include "example_common.h"
#include "viewer.h"

template <typename T> static T fi(int n) { return hop::scalar_traits<T>::from_int(n); }
template <typename T> static T ff(float f) { return hop::scalar_traits<T>::from_milli((int)(f * 1000.0f)); }
// Read a scalar back as float for the stats; exact when T is float.
template <typename T> static float fl(T v) { return (float)ex::dbl(v); }

struct options {
	bool headless = false;
	int ticks = 400;
	int room_half = 6, room_height = 12;
	float cor = 0.6f, wall_cor = 0.6f, friction = 0.5f;
	bool roll = true, sweep_slide = false;
	// The solver settings: below zero leaves the simulator's default.
	int iters = -1, pos_iters = -1, shock_iters = -1, avg_normals = -1, sleep_ticks = -1;
	float sleep_speed = -1, micro = -1;
	int order = 0; // +1 coloured, -1 sequential, 0 the simulator's default
};

template <typename T, typename Q>
static void make_wall(hop::simulator<T, Q> & sim, const options & o, hop::aa_box<T> box, hop::vec3<T> pos) {
	auto w = std::make_shared<hop::solid<T, Q>>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(T{});
	hop::material<T> wall;
	wall.restitution = ff<T>(o.wall_cor);
	// Friction is safe under the speculative pipeline (see run()): the COM-split
	// NGS position correction is order-independent, so friction no longer ratchets
	// the pile into a corner the way the old per-body push-out did. It's also the
	// physical way to drain the pile's residual slosh — unlike viscous contact
	// damping, which (lacking a Coulomb cone) would glue balls to the walls.
	// The spheres carry a real moment of inertia (see run()), so friction at a
	// contact spins them up: they *roll* against the walls and each other instead of
	// grinding into the static mid-air arches that non-rolling spheres used to freeze
	// into. That rolling is what gives the pile its natural demo_stress_rp3d-like
	// settle, so we run a moderate 0.5 (rather than the old rolling-less 0.2 crutch).
	wall.static_friction = ff<T>(o.friction);
	wall.dynamic_friction = ff<T>(o.friction);
	w->set_material(wall);
	w->add_shape(std::make_shared<hop::shape<T, Q>>(box));
	w->set_position(pos);
	sim.add_solid(w);  // the bvh_manager registers it too, as static
}

template <typename T, typename Q> static void run(const options & o) {
	using tr = hop::scalar_traits<T>;

	const int   ROOM_HALF   = o.room_half;
	const int   ROOM_HEIGHT = o.room_height;
	constexpr float SPHERE_R = 0.28f;
	// Grid spacing between centers: diameter + small gap
	constexpr float SPACING = SPHERE_R * 2.2f;
	const int   COLS        = (int)((ROOM_HALF * 2.0f) / SPACING);
	const int   Z_LAYERS    = (int)(ROOM_HEIGHT / SPACING);
	const int   COUNT       = COLS * COLS * Z_LAYERS;

	hop::simulator<T, Q> sim;
	hop::bvh_manager<T, Q> bvh;
	sim.set_manager(&bvh);
	// Resolve every body with the speculative contact mode (discover -> solve ->
	// integrate, with the NGS position solver). It removes the sweep_slide path's
	// structural energy injection, so the pile actually dissipates and settles
	// instead of churning forever — and it lets us use real friction (above) to
	// drain the slosh, dropping the old viscous-damping crutch (which glued balls to
	// the walls). Set as the simulator default so every sphere and wall added below
	// inherits it (see solid::set_contact_mode for the per-body override).
	auto config = sim.get_config();
	config.default_contact_mode = o.sweep_slide ? hop::contact_mode::sweep_slide : hop::contact_mode::speculative;
	if (o.iters >= 0) config.solver_iterations = o.iters;
	if (o.pos_iters >= 0) config.position_iterations = o.pos_iters;
	if (o.shock_iters >= 0) config.shock_iterations = o.shock_iters;
	if (o.avg_normals >= 0) config.average_normals = o.avg_normals != 0;
	if (o.sleep_ticks >= 0) config.deactivate_count = o.sleep_ticks;
	if (o.sleep_speed >= 0) config.deactivate_speed = tr::from_milli((int)(o.sleep_speed * 1000));
	if (o.micro >= 0) config.micro_collision_threshold = ff<T>(o.micro);
	if (o.order != 0) config.contact_order = o.order > 0 ? hop::solver_order::coloured : hop::solver_order::sequential;
	const bool coloured = config.contact_order == hop::solver_order::coloured;
	sim.set_config(config);

	T half  = fi<T>(ROOM_HALF);
	T hgt   = fi<T>(ROOM_HEIGHT);
	T thick = fi<T>(1);
	T zero  = T{};

	// Floor and ceiling extend beyond the side walls so that at every wall-floor
	// edge the floor's top face is always the nearest Minkowski face for any
	// sphere in the corner. Without this, when two Minkowski boxes overlap at a
	// corner the nearest-face tie-break can return the wrong normal, giving the
	// sphere a sideways impulse that doesn't resolve the floor overlap.
	T outer = half + thick;

	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(-outer, -outer, -thick), hop::vec3<T>(outer, outer, zero)),
	    hop::vec3<T>());                                                         // floor
	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(-outer, -outer, zero), hop::vec3<T>(outer, outer, thick)),
	    hop::vec3<T>(zero, zero, hgt));                                          // ceiling
	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(-thick, -half, zero), hop::vec3<T>(zero, half, hgt)),
	    hop::vec3<T>(-half, zero, zero));                                        // -X
	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(zero, -half, zero), hop::vec3<T>(thick, half, hgt)),
	    hop::vec3<T>(half, zero, zero));                                         // +X
	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(-half, -thick, zero), hop::vec3<T>(half, zero, hgt)),
	    hop::vec3<T>(zero, -half, zero));                                        // -Y
	make_wall(sim, o,
	    hop::aa_box<T>(hop::vec3<T>(-half, zero, zero), hop::vec3<T>(half, thick, hgt)),
	    hop::vec3<T>(zero, half, zero));                                         // +Y

	// 3D grid filling the room interior with random velocities in all directions.
	// The simulator runs under default gravity (-9.81 Z) and these spheres keep
	// the default gravity coefficient, so they fall and settle into a pile on the
	// floor — this is a settling-under-load stress test, not a zero-g gas.
	// Every ball is made of the same stuff, so they share one material.
	hop::material<T> ball;
	// restitution_combine::maximum resolves each contact at the higher of the
	// two materials' COR (walls and balls are both 0.6 by default).
	ball.combine = hop::restitution_combine::maximum;
	ball.restitution = ff<T>(o.cor);
	// Friction (0.5, matches the walls) gives each contact a tangential force; with
	// the finite inertia set below that force is what actually rolls the balls. See
	// make_wall for the full rationale.
	ball.static_friction = ff<T>(o.friction);
	ball.dynamic_friction = ff<T>(o.friction);

	std::vector<std::shared_ptr<hop::solid<T, Q>>> spheres;
	spheres.reserve(COUNT);
	for (int i = 0; i < COUNT; ++i) {
		auto s = std::make_shared<hop::solid<T, Q>>();
		s->set_mass(tr::one());
		s->set_material(ball);
		s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::sphere<T>(ff<T>(SPHERE_R))));
		// Give the sphere a real moment of inertia so it spins under contact torque
		// (dynamic rotation is opt-in in hop — a body with zero inv-inertia never
		// rotates, see solid::rotates_dynamically). Solid sphere: I = 2/5·m·r², with
		// m=1 and r=SPHERE_R. Without this the balls only slide; with it they roll.
		if (o.roll) {
			constexpr float SPHERE_I = 0.4f * SPHERE_R * SPHERE_R;
			s->set_inertia(hop::vec3<T>(ff<T>(SPHERE_I), ff<T>(SPHERE_I), ff<T>(SPHERE_I)));
		}

		int   layer = i / (COLS * COLS);
		int   rem   = i % (COLS * COLS);
		int   col   = rem % COLS;
		int   row   = rem / COLS;
		// Center the grid in the room (COLS columns span (COLS-1)*SPACING).
		float x     = (col - (COLS - 1) * 0.5f) * SPACING;
		float y     = (row - (COLS - 1) * 0.5f) * SPACING;
		float z     = SPACING * 0.5f + layer * SPACING;
		// Pseudo-random velocity in all three axes
		float vx    = ((i * 7  + 3) % 21 - 10) * 0.5f;
		float vy    = ((i * 13 + 5) % 21 - 10) * 0.5f;
		float vz    = ((i * 17 + 9) % 21 - 10) * 0.5f;
		s->set_position(hop::vec3<T>(ff<T>(x), ff<T>(y), ff<T>(z)));
		s->set_velocity(hop::vec3<T>(ff<T>(vx), ff<T>(vy), ff<T>(vz)));
		s->activate();
		sim.add_solid(s);
		spheres.push_back(std::move(s));
	}

	// Headless path: run the identical scene for a fixed number of ticks and report,
	// without opening a window or rendering. Same sim.update call the interactive loop
	// uses below, so a profile reflects the real demo.
	if (o.headless) {
		std::printf("scene: %d spheres  room=%dx%dx%d  iters=%d  COR=%.2f  wall COR=%.2f  friction=%.2f  %s  %s  %s  %s\n",
		            COUNT, ROOM_HALF * 2, ROOM_HALF * 2, ROOM_HEIGHT, sim.get_config().solver_iterations, o.cor, o.wall_cor,
		            o.friction, o.roll ? "rolling" : "non-rotating", o.sweep_slide ? "sweep_slide" : "speculative",
		            coloured ? "coloured" : "sequential", ex::scalar_name<T, Q>());
		std::printf("%7s %9s %7s %12s %8s %8s\n", "tick", "ms/tick", "asleep", "KE", "maxV", "meanZ");
		double prevKE = 0;
		int finalAsleep = 0, totalBreach = 0, finalBelow = 0;
		float finalKE = 0, finalMeanZ = 0, finalMinZ = 0, finalComX = 0, finalComY = 0;
		double physics = 0, sample_physics = 0;
		int sample_from = 1;
		for (int t = 1; t <= o.ticks; ++t) {
			const auto t0 = std::chrono::steady_clock::now();
			sim.update(tr::from_milli(16));
			const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
			physics += ms;
			sample_physics += ms;

			// Cheap O(n) stats every tick so a transient is never missed between samples.
			float ke = 0, maxv = 0, minz = 1e9f, sumz = 0, sumx = 0, sumy = 0;
			int below = 0, asleep = 0;
			for (auto & s : spheres) {
				auto pT = s->get_position();
				auto vT = s->get_velocity();
				struct { float x, y, z; } p { fl(pT.x), fl(pT.y), fl(pT.z) }, v { fl(vT.x), fl(vT.y), fl(vT.z) };
				float sp2 = v.x * v.x + v.y * v.y + v.z * v.z;
				ke += 0.5f * sp2;
				maxv = std::max(maxv, std::sqrt(sp2));
				minz = std::min(minz, p.z);
				sumz += p.z; sumx += p.x; sumy += p.y;
				if (p.z < SPHERE_R - 0.05f) ++below;   // a sphere center this low has breached the floor
				if (!s->active()) ++asleep;
			}
			if (below > 0) ++totalBreach;

			bool spike = t > 120 && ke > prevKE * 1.5f && ke - prevKE > 100.0f;  // the "hotspot"
			if (t % 100 == 0 || t == 1 || spike) {
				std::printf("%7d %9.2f %7d %12.1f %8.2f %8.3f%s\n", t, sample_physics / (t - sample_from + 1), asleep, ke,
				            maxv, sumz / spheres.size(), spike ? "  <-- KE SPIKE" : "");
				sample_physics = 0;
				sample_from = t + 1;
			}
			prevKE = ke;
			finalAsleep = asleep; finalKE = ke; finalMeanZ = sumz / spheres.size();
			finalBelow = below; finalMinZ = minz;
			finalComX = sumx / spheres.size(); finalComY = sumy / spheres.size();
		}
		std::printf("DONE  time=%.2fs  per-tick=%.2fms  asleep=%d/%d  finalKE=%.2f  meanZ=%.3f  breachTicks=%d  finalBelow=%d  finalMinZ=%.3f  COM=(%+.3f,%+.3f)",
		            physics / 1000, physics / o.ticks, finalAsleep, COUNT, finalKE, finalMeanZ, totalBreach, finalBelow,
		            finalMinZ, finalComX, finalComY);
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
			std::printf("  state=%016llx", h);
		}
		std::printf("\n");
		return;
	}

	InitWindow(1280, 720, "hop — stress test");
	SetTargetFPS(120);

	bool  paused    = false;
	float phys_ms   = 0.0f;
	view::orbit cam;
	cam.tz    = ROOM_HEIGHT * 0.5f;
	cam.dist  = 2.6f * std::max(ROOM_HALF * 2, ROOM_HEIGHT);
	cam.pitch = 0.32f;
	cam.yaw   = 0.2f;
	cam.spin  = true;

	while (!WindowShouldClose()) {
		float dt = GetFrameTime();
		if (dt > 0.1f)
			dt = 0.1f;

		if (IsKeyPressed(KEY_SPACE)) paused = !paused;
		cam.spin = !paused;
		cam.update(dt);

		if (!paused) {
			auto t0 = std::chrono::high_resolution_clock::now();
			sim.update(tr::from_milli(16));
			auto t1 = std::chrono::high_resolution_clock::now();
			phys_ms   = std::chrono::duration<float, std::milli>(t1 - t0).count();
		}

		BeginDrawing();
		ClearBackground({ 12, 12, 20, 255 });
		BeginMode3D(cam.camera());

		// Room wireframe (raylib Y-up: X∈[-half,half], Y∈[0,height], Z∈[-half,half])
		const float W = (float)(ROOM_HALF * 2);
		const float H = (float)ROOM_HEIGHT;
		DrawCubeWires({ 0.0f, H * 0.5f, 0.0f }, W, H, W, { 50, 50, 80, 255 });
		DrawCube(     { 0.0f, -0.02f,   0.0f }, W, 0.04f, W, { 30, 30, 60, 220 });

		for (auto & s : spheres) {
			Vector3 p     = view::to_rl(s->get_position());
			float   speed = tr::to_float(hop::length(s->get_velocity()));
			Color   color = s->active() ? view::heat_color(speed) : GRAY;
			DrawSphereEx(p, SPHERE_R, 4, 6, color);
		}
		// Body-fixed axles so the spin is visible. A pass of their own: raylib opens a
		// new draw call at every triangles/lines switch, so interleaving them with the
		// spheres cost two draw calls per ball.
		if (o.roll)
			for (auto & s : spheres) {
				const hop::mat3<Q> & R = s->get_orientation();
				hop::vec3<T> pole(T{}, T{}, ff<T>(SPHERE_R));
				hop::vec3<T> axis;
				hop::mul(axis, R, pole);
				hop::vec3<T> a = s->get_position(), b = s->get_position();
				hop::add(a, axis);
				hop::sub(b, axis);
				DrawLine3D(view::to_rl(a), view::to_rl(b), { 10, 10, 15, 255 });
			}

		EndMode3D();

		// HUD
		int   fps       = GetFPS();
		Color fps_color = fps >= 50 ? GREEN : fps >= 30 ? YELLOW : RED;
		DrawText(TextFormat("FPS:     %d", fps),                       12, 12, 22, fps_color);
		int sleeping = 0;
		for (auto & s : spheres) if (!s->active()) ++sleeping;
		DrawText(TextFormat("Objects: %d  (sleep: %d)", COUNT, sleeping), 12, 38, 22, WHITE);
		Color pc = phys_ms < 8.0f ? GREEN : phys_ms < 16.0f ? YELLOW : RED;
		DrawText(TextFormat("Physics: %.1f ms", (double)phys_ms),      12, 64, 22, pc);
		DrawText(TextFormat("Scalar: %s", ex::scalar_name<T, Q>()), 12, 92, 22, WHITE);
		DrawText(TextFormat("iters %d   COR %.2f / wall %.2f   friction %.2f   %s   %s   %s",
		                    sim.get_config().solver_iterations, o.cor, o.wall_cor, o.friction,
		                    o.roll ? "rolling" : "non-rotating", o.sweep_slide ? "sweep_slide" : "speculative",
		                    coloured ? "coloured" : "sequential"),
		         12, 120, 18, { 170, 170, 200, 255 });

		if (paused)
			DrawText("PAUSED", 560, 330, 48, { 255, 220, 60, 220 });

		DrawText("Space : pause   drag/arrows : orbit   wheel/+- : zoom", 12, 700, 16, { 90, 90, 120, 255 });

		EndDrawing();
	}

	CloseWindow();
}

// The options; exits with a message on one it doesn't know.
static options parse(int argc, char ** argv) {
	options o;
	auto need = [&](int & i) -> const char * {
		if (i + 1 >= argc) {
			std::fprintf(stderr, "%s needs a value\n", argv[i]);
			std::exit(2);
		}
		return argv[++i];
	};
	for (int i = 1; i < argc; ++i) {
		const std::string a = argv[i];
		if (a == "--headless") o.headless = true;
		else if (a == "--room") o.room_half = std::atoi(need(i));
		else if (a == "--height") o.room_height = std::atoi(need(i));
		else if (a == "--cor") o.cor = (float)std::atof(need(i));
		else if (a == "--wall-cor") o.wall_cor = (float)std::atof(need(i));
		else if (a == "--friction") o.friction = (float)std::atof(need(i));
		else if (a == "--no-roll") o.roll = false;
		else if (a == "--sweep-slide") o.sweep_slide = true;
		else if (a == "--iters") o.iters = std::atoi(need(i));
		else if (a == "--pos-iters") o.pos_iters = std::atoi(need(i));
		else if (a == "--shock-iters") o.shock_iters = std::atoi(need(i));
		else if (a == "--avg-normals") o.avg_normals = std::atoi(need(i));
		else if (a == "--sleep-speed") o.sleep_speed = (float)std::atof(need(i));
		else if (a == "--sleep-ticks") o.sleep_ticks = std::atoi(need(i));
		else if (a == "--micro") o.micro = (float)std::atof(need(i));
		else if (a == "--coloured") o.order = 1;
		else if (a == "--sequential") o.order = -1;
		else if (!a.empty() && a[0] != '-') o.ticks = std::max(1, std::atoi(a.c_str()));
		else {
			std::fprintf(stderr, "unknown option %s (see the top of demo_stress.cpp)\n", a.c_str());
			std::exit(2);
		}
	}
	return o;
}

int main(int argc, char ** argv) {
	setvbuf(stdout, nullptr, _IOLBF, 0);  // line-buffer so streamed/redirected output is live
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	const options o = parse(argc, argv);
	ex::with_scalars(kind, [&](auto tag, auto qtag) { run<typename decltype(tag)::type, typename decltype(qtag)::type>(o); });
	return 0;
}
