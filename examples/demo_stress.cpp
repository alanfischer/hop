// demo_stress.cpp — Stress test: box packed full of bouncing spheres.
// Demonstrates BVH broad-phase performance under high object count.
// Space : pause
//
// Headless profiling mode (no window, no rendering — runs the identical scene
// and physics, prints per-tick timing): pass --headless [steps]. This is the
// single source of truth for both the interactive demo and profiling; drive it
// with scripts/profile_stress.sh for a self-time function breakdown.
//   ./demo_stress --headless 400
//
// Pass a scalar flag to pick the arithmetic: --float (default), --double,
// --fixed16, --fixed32, or --fixed (= --fixed16). See example_common.h.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include "example_common.h"
#include <raylib.h>
#include <vector>

template <typename T> static T fi(int n) { return hop::scalar_traits<T>::from_int(n); }
template <typename T> static T ff(float f) { return hop::scalar_traits<T>::from_milli((int)(f * 1000.0f)); }

// Hop is Z-up, raylib is Y-up — swap Y and Z
template <typename T> static Vector3 to_rl(const hop::vec3<T> & v) {
	using tr = hop::scalar_traits<T>;
	return { tr::to_float(v.x), tr::to_float(v.z), tr::to_float(v.y) };
}

// Speed → color: blue (still) → green → yellow → red (fast)
static Color heat_color(float speed) {
	float t = std::min(speed / 12.0f, 1.0f);
	if (t < 0.5f) {
		float s = t * 2.0f;
		return { 0, (unsigned char)(80 + 175 * s), (unsigned char)(255 - 200 * s), 255 };
	}
	float s = (t - 0.5f) * 2.0f;
	return { (unsigned char)(255 * s), (unsigned char)(255 * (1.0f - s)), 0, 255 };
}

template <typename T, typename Q>
static std::shared_ptr<hop::solid<T, Q>> make_wall(hop::simulator<T, Q> & sim,
                                                 hop::aa_box<T> box,
                                                 hop::vec3<T> pos) {
	auto w = std::make_shared<hop::solid<T, Q>>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(T{});
	hop::material<T> wall;
	wall.restitution = ff<T>(0.6f);
	// Friction is safe under the speculative pipeline (see run()): the COM-split
	// NGS position correction is order-independent, so friction no longer ratchets
	// the pile into a corner the way the old per-body push-out did. It's also the
	// physical way to drain the pile's residual slosh — unlike viscous contact
	// damping, which (lacking a Coulomb cone) would glue balls to the walls.
	// The spheres now carry a real moment of inertia (see run()), so friction at a
	// contact spins them up: they *roll* against the walls and each other instead of
	// grinding into the static mid-air arches that non-rolling spheres used to freeze
	// into. That rolling is what gives the pile its natural demo_stress_rp3d-like
	// settle, so we run a moderate 0.5 (rather than the old rolling-less 0.2 crutch).
	wall.static_friction = ff<T>(0.5f);
	wall.dynamic_friction = ff<T>(0.5f);
	w->set_material(wall);
	w->add_shape(std::make_shared<hop::shape<T, Q>>(box));
	w->set_position(pos);
	sim.add_solid(w);  // the bvh_manager registers it too, as static
	return w;
}

template <typename T, typename Q> static void run(bool headless, int steps) {
	using tr = hop::scalar_traits<T>;

	constexpr int   ROOM_HALF   = 6;
	constexpr int   ROOM_HEIGHT = 12;
	constexpr float SPHERE_R    = 0.28f;
	// Grid spacing between centers: diameter + small gap
	constexpr float SPACING     = SPHERE_R * 2.2f;
	constexpr int   COLS        = (int)((ROOM_HALF * 2.0f) / SPACING);
	constexpr int   Z_LAYERS    = (int)(ROOM_HEIGHT / SPACING);
	constexpr int   COUNT       = COLS * COLS * Z_LAYERS;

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
	config.default_contact_mode = hop::contact_mode::speculative;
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

	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(-outer, -outer, -thick), hop::vec3<T>(outer, outer, zero)),
	    hop::vec3<T>());                                                         // floor
	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(-outer, -outer, zero), hop::vec3<T>(outer, outer, thick)),
	    hop::vec3<T>(zero, zero, hgt));                                          // ceiling
	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(-thick, -half, zero), hop::vec3<T>(zero, half, hgt)),
	    hop::vec3<T>(-half, zero, zero));                                        // -X
	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(zero, -half, zero), hop::vec3<T>(thick, half, hgt)),
	    hop::vec3<T>(half, zero, zero));                                         // +X
	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(-half, -thick, zero), hop::vec3<T>(half, zero, hgt)),
	    hop::vec3<T>(zero, -half, zero));                                        // -Y
	make_wall(sim,
	    hop::aa_box<T>(hop::vec3<T>(-half, zero, zero), hop::vec3<T>(half, thick, hgt)),
	    hop::vec3<T>(zero, half, zero));                                         // +Y

	// 3D grid filling the room interior with random velocities in all directions.
	// The simulator runs under default gravity (-9.81 Z) and these spheres keep
	// the default gravity coefficient, so they fall and settle into a pile on the
	// floor — this is a settling-under-load stress test, not a zero-g gas.
	// Every ball is made of the same stuff, so they share one material.
	hop::material<T> ball;
	// restitution_combine::maximum resolves each contact at the higher of the
	// two materials' COR (walls and balls are both 0.6 here).
	ball.combine = hop::restitution_combine::maximum;
	ball.restitution = ff<T>(0.6f);
	// Friction (0.5, matches the walls) gives each contact a tangential force; with
	// the finite inertia set below that force is what actually rolls the balls. See
	// make_wall for the full rationale.
	ball.static_friction = ff<T>(0.5f);
	ball.dynamic_friction = ff<T>(0.5f);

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
		constexpr float SPHERE_I = 0.4f * SPHERE_R * SPHERE_R;
		s->set_inertia(hop::vec3<T>(ff<T>(SPHERE_I), ff<T>(SPHERE_I), ff<T>(SPHERE_I)));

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

	// Headless profiling path: run the identical scene for a fixed number of ticks
	// and report timing, without opening a window or rendering. Same sim.update
	// call the interactive loop uses below, so the profile reflects the real demo.
	if (headless) {
		std::printf("headless: %d spheres, %d steps, %s\n", COUNT, steps, ex::scalar_name<T, Q>());
		auto t0     = std::chrono::high_resolution_clock::now();
		auto bucket = t0;
		for (int s = 0; s < steps; ++s) {
			sim.update(tr::from_milli(16));
			if ((s + 1) % 100 == 0) {
				auto   now = std::chrono::high_resolution_clock::now();
				double ms  = std::chrono::duration<double, std::milli>(now - bucket).count();
				int    sleeping = 0;
				for (auto & sp : spheres)
					if (!sp->active()) ++sleeping;
				std::printf("  ticks %4d-%-4d  per-tick: %6.2f ms   sleep: %d/%d\n",
				            s + 2 - 100, s + 1, ms / 100.0, sleeping, COUNT);
				bucket = now;
			}
		}
		auto   t1    = std::chrono::high_resolution_clock::now();
		double total = std::chrono::duration<double, std::milli>(t1 - t0).count();
		std::printf("total: %.1f ms   per-tick: %.2f ms\n", total, total / steps);
		return;
	}

	InitWindow(1280, 720, "hop — stress test");
	SetTargetFPS(120);

	bool  paused    = false;
	float cam_angle = 0.2f;
	float phys_ms   = 0.0f;

	while (!WindowShouldClose()) {
		float dt = GetFrameTime();
		if (dt > 0.1f)
			dt = 0.1f;

		if (IsKeyPressed(KEY_SPACE)) paused = !paused;

		if (!paused) {
			auto t0 = std::chrono::high_resolution_clock::now();
			sim.update(tr::from_milli(16));
			auto t1 = std::chrono::high_resolution_clock::now();
			phys_ms   = std::chrono::duration<float, std::milli>(t1 - t0).count();
			cam_angle += 0.15f * dt;
		}

		// Orbiting camera — room center in raylib Y-up is (0, ROOM_HEIGHT/2, 0)
		Camera3D cam  = {};
		cam.position  = { 30.0f * cosf(cam_angle), 10.0f, 30.0f * sinf(cam_angle) };
		cam.target    = { 0.0f, (float)ROOM_HEIGHT * 0.5f, 0.0f };
		cam.up        = { 0.0f, 1.0f, 0.0f };
		cam.fovy      = 55.0f;
		cam.projection = CAMERA_PERSPECTIVE;

		BeginDrawing();
		ClearBackground({ 12, 12, 20, 255 });
		BeginMode3D(cam);

		// Room wireframe (raylib Y-up: X∈[-6,6], Y∈[0,12], Z∈[-6,6])
		const float W = (float)(ROOM_HALF * 2);
		const float H = (float)ROOM_HEIGHT;
		DrawCubeWires({ 0.0f, H * 0.5f, 0.0f }, W, H, W, { 50, 50, 80, 255 });
		DrawCube(     { 0.0f, -0.02f,   0.0f }, W, 0.04f, W, { 30, 30, 60, 220 });

		for (auto & s : spheres) {
			Vector3 p     = to_rl(s->get_position());
			float   speed = tr::to_float(hop::length(s->get_velocity()));
			Color   color = s->active() ? heat_color(speed) : GRAY;
			DrawSphereEx(p, SPHERE_R, 4, 6, color);
		}
		// Body-fixed axles so the spin is visible. A pass of their own: raylib opens a
		// new draw call at every triangles/lines switch, so interleaving them with the
		// spheres cost two draw calls per ball.
		for (auto & s : spheres) {
			const hop::mat3<Q> & R = s->get_orientation();
			hop::vec3<T> pole(T{}, T{}, ff<T>(SPHERE_R));
			hop::vec3<T> axis;
			hop::mul(axis, R, pole);
			hop::vec3<T> a = s->get_position(), b = s->get_position();
			hop::add(a, axis);
			hop::sub(b, axis);
			DrawLine3D(to_rl(a), to_rl(b), { 10, 10, 15, 255 });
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

		if (paused)
			DrawText("PAUSED", 560, 330, 48, { 255, 220, 60, 220 });

		DrawText("Space : pause", 12, 700, 16, { 90, 90, 120, 255 });

		EndDrawing();
	}

	CloseWindow();
}

int main(int argc, char ** argv) {
	const ex::scalar_pair kind = ex::parse_scalars(argc, argv);
	bool headless = false;
	int  steps    = 400;
	for (int i = 1; i < argc; ++i) {
		if (std::strcmp(argv[i], "--headless") == 0)
			headless = true;
		else
			steps = std::atoi(argv[i]);
	}
	ex::with_scalars(kind, [&](auto tag, auto qtag) { run<typename decltype(tag)::type, typename decltype(qtag)::type>(headless, steps); });
	return 0;
}
