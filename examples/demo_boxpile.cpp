// demo_boxpile.cpp — a resting pile of spinning boxes, for the contact solver.
//
// The scene is scenes::build_box_pile (bench/main.cpp's setup_pile_scene) on an 80 m
// floor, gravity -20, speculative contacts, sleep off so the pile keeps solving.
//
// It opens a window by default and settles the pile one 16 ms tick a frame:
//   Space : pause   R : rebuild   O : coloured <-> sequential (rebuilds)
//   T : throw a heavy box at the pile   drag / arrows : orbit   wheel / +- : zoom
//
// --headless settles 100 ticks, then times 150 more, and prints the seconds, the mean
// box height, and an FNV hash of every solid's state (scenes::hash_state).
// The hash of a coloured run must not depend on the SIMD width (compare a build with
// -DHOP_NO_SIMD, the default SSE2 one and one with -mavx2, all with -ffp-contract=off).
//
// Usage: demo_boxpile [side] [layers] [iterations] [coloured] [--headless]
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
#include "scenes.h"
#include "viewer.h"

using namespace hop;

struct options {
	int side = 8, layers = 8, iterations = 16;
	bool coloured = false;
};

template <typename T, typename Q> struct world {
	bvh_manager<T, Q> bvh; // declared before sim, so it outlives it
	simulator<T, Q> sim;
	scenes::scene<simulator<T, Q>> pile;

	explicit world(const options & o) {
		using tr = scalar_traits<T>;
		sim.set_manager(&bvh);
		sim.set_gravity({ T {}, T {}, -tr::from_int(20) });
		auto config = sim.get_config();
		config.default_contact_mode = contact_mode::speculative;
		config.deactivate_count = 0;
		config.solver_iterations = o.iterations;
		config.contact_order = o.coloured ? solver_order::coloured : solver_order::sequential;
		sim.set_config(config);
		pile = scenes::build_box_pile(sim, o.side, o.layers, 40);
	}

	double mean_z() const {
		double z = 0;
		const int boxes = static_cast<int>(pile.bodies.size()) - pile.first_dynamic;
		for (int i = pile.first_dynamic; i < static_cast<int>(pile.bodies.size()); ++i)
			z += ex::dbl(pile.bodies[i]->get_position().z);
		return boxes ? z / boxes : 0.0;
	}
};

template <typename T, typename Q> static int run_headless(const options & o) {
	using tr = scalar_traits<T>;
	world<T, Q> w(o);
	const T dt = tr::from_milli(16);
	for (int i = 0; i < 100; ++i)
		w.sim.update(dt);
	const auto t0 = std::chrono::steady_clock::now();
	for (int i = 0; i < 150; ++i)
		w.sim.update(dt);
	const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

	uint64_t h = scenes::fnv_basis;
	for (auto & s : w.sim.get_solids())
		h = scenes::hash_state(h, *s);
	std::printf("boxpile %dx%dx%d iters %d %s: %.4f s, mean z %.4f, hash %016llx\n", o.side, o.side, o.layers,
	            o.iterations, o.coloured ? "coloured" : "sequential", secs, w.mean_z(), static_cast<unsigned long long>(h));
	return 0;
}

template <typename T, typename Q> static int run_window(options o) {
	using tr = scalar_traits<T>;
	auto w = std::make_unique<world<T, Q>>(o);
	std::vector<std::shared_ptr<solid<T, Q>>> thrown;

	InitWindow(1280, 720, "hop — box pile");
	SetTargetFPS(60);
	view::orbit cam;
	cam.tz = o.layers * 0.43f * 0.5f;
	cam.dist = o.side * 0.41f * 2.2f + o.layers * 0.6f + 4;
	cam.pitch = 0.45f;

	bool paused = false;
	int tick = 0;
	float phys_ms = 0;
	while (!WindowShouldClose()) {
		const float frame = std::min(GetFrameTime(), 0.1f);
		cam.update(frame);
		if (IsKeyPressed(KEY_SPACE))
			paused = !paused;
		if (IsKeyPressed(KEY_R) || IsKeyPressed(KEY_O)) {
			if (IsKeyPressed(KEY_O))
				o.coloured = !o.coloured;
			thrown.clear();
			w = std::make_unique<world<T, Q>>(o);
			tick = 0;
		}
		if (IsKeyPressed(KEY_T)) {
			// From the camera's side of the pile, a little above it, at the pile's centre.
			const Camera3D c = cam.camera();
			const float dx = c.target.x - c.position.x, dy = c.target.z - c.position.z;
			const float len = std::sqrt(dx * dx + dy * dy);
			const float reach = o.side * 0.41f + 3;
			auto b = std::make_shared<solid<T, Q>>();
			b->set_mass(tr::from_int(4));
			b->set_inertia(ex::vec<T>(0.24, 0.24, 0.24)); // m (2h)² / 6, h = 0.3
			b->add_shape(std::make_shared<shape<T, Q>>(aa_box<T>(tr::from_milli(300))));
			b->set_position(ex::vec<T>(cam.tx - dx / len * reach, cam.ty - dy / len * reach, cam.tz + 1.5));
			b->set_velocity(ex::vec<T>(dx / len * 16, dy / len * 16, 1));
			b->set_angular_velocity(ex::vec<Q>(2, 3, 1));
			w->sim.add_solid(b);
			thrown.push_back(b);
		}

		if (!paused) {
			const auto t0 = std::chrono::steady_clock::now();
			w->sim.update(tr::from_milli(16));
			phys_ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
			++tick;
		}

		BeginDrawing();
		ClearBackground({ 18, 18, 26, 255 });
		BeginMode3D(cam.camera());
		DrawPlane({ 0, 0, 0 }, { 40, 40 }, { 34, 34, 48, 255 });
		DrawGrid(40, 1.0f);
		const auto & bodies = w->pile.bodies;
		for (size_t i = w->pile.first_dynamic; i < bodies.size(); ++i)
			view::draw_solid(*bodies[i], view::heat_color(view::fl(length(bodies[i]->get_velocity())), 4.0f));
		for (auto & b : thrown)
			view::draw_solid(*b, ORANGE);
		EndMode3D();

		DrawText(TextFormat("%dx%dx%d boxes   iterations %d   %s   %s", o.side, o.side, o.layers, o.iterations,
		                    o.coloured ? "coloured" : "sequential", ex::scalar_name<T, Q>()),
		         12, 12, 20, RAYWHITE);
		DrawText(TextFormat("tick %d   mean z %.4f m   physics %.2f ms", tick, w->mean_z(), (double)phys_ms), 12, 38, 20,
		         phys_ms < 16 ? GREEN : YELLOW);
		if (paused)
			DrawText("PAUSED", 580, 330, 40, { 255, 220, 60, 220 });
		DrawText("Space: pause   R: rebuild   O: solver order   T: throw   drag/arrows: orbit   wheel/+-: zoom", 12, 694,
		         16, { 120, 120, 150, 255 });
		EndDrawing();
	}
	CloseWindow();
	return 0;
}

int main(int argc, char ** argv) {
	const ex::scalar_pair kinds = ex::parse_scalars(argc, argv);
	bool headless = false;
	int kept = 1;
	for (int i = 1; i < argc; ++i)
		if (std::strcmp(argv[i], "--headless") == 0)
			headless = true;
		else
			argv[kept++] = argv[i];
	argc = kept;
	options o;
	if (argc > 1) o.side = std::atoi(argv[1]);
	if (argc > 2) o.layers = std::atoi(argv[2]);
	if (argc > 3) o.iterations = std::atoi(argv[3]);
	o.coloured = argc > 4 && (std::strcmp(argv[4], "coloured") == 0 || std::strcmp(argv[4], "1") == 0);
	return ex::with_scalars(kinds, [&](auto t, auto q) {
		using T = typename decltype(t)::type;
		using Q = typename decltype(q)::type;
		return headless ? run_headless<T, Q>(o) : run_window<T, Q>(o);
	});
}
