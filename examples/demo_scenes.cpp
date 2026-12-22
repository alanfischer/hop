// demo_scenes.cpp — the shared scenes of examples/scenes.h, in a window.
//
// headless_fingerprint and headless_scalars measure most of these scenes across scalars,
// contact modes and solver orders without drawing them; this shows any one of them
// running, in any one of those settings:
//
//   1  bounce      demo_bounce's room: every shape, springs and ropes, elastic
//   2  tumble      boxes, spheres and capsules tumbling down a tilted floor
//   3  turntable   riders carried round by a spinning table (the table is drawn still:
//                  hop carries by its angular velocity, without turning it)
//   4  spinners    three free bodies spinning in zero gravity; the middle one flips
//   5  pile        216 boxes and spheres with friction settling and sleeping in a room
//   6  tower       a Jenga-style tower of 39 planks, standing until something knocks it
//
//   S : speculative <-> sweep_slide   O : coloured <-> sequential (both rebuild)
//   R : rebuild   Space : pause   Enter : one tick while paused
//   drag / arrows : orbit   wheel / +- : zoom
//
// It steps 1/64 s ticks in real time, as headless_fingerprint does. Bodies are
// coloured by speed, and grey once asleep.
//
// Usage: demo_scenes [1-6 | bounce | tumble | turntable | spinners | pile | tower] [scalar flags]
// (--float, --fixed16, --rot-fixed16, ...: see example_common.h).

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <iterator>
#include <memory>
#include "example_common.h"
#include "scenes.h"
#include "viewer.h"

namespace {

// The scenes in key order, with where the camera looks (height, distance). world()
// builds them in the same order.
struct scene_info {
	const char * name;
	float look_z, dist;
};
constexpr scene_info scene_table[] = {
	{ "bounce", 3, 14 }, { "tumble", 0.5f, 15 }, { "turntable", 0, 15 }, { "spinners", 3, 10 }, { "pile", 1.5f, 15 },
	{ "tower", 2, 11 },
};
constexpr int scene_count = static_cast<int>(std::size(scene_table));

template <typename T, typename Q> struct world {
	using Sim = hop::simulator<T, Q>;
	hop::bvh_manager<T, Q> bvh; // declared before sim, so it outlives it
	Sim sim;
	scenes::scene<Sim> sc;
	double time = 0;

	world(int scene, bool speculative, bool coloured) {
		auto c = sim.get_config();
		c.default_contact_mode = speculative ? hop::contact_mode::speculative : hop::contact_mode::sweep_slide;
		c.contact_order = coloured ? hop::solver_order::coloured : hop::solver_order::sequential;
		sim.set_config(c);
		switch (scene) { // scene_table's order
		case 1: sc = scenes::build_tumble(sim); break;
		case 2: sc = scenes::build_turntable(sim); break;
		case 3: sc = scenes::build_spinners(sim); break;
		case 4:
			sim.set_manager(&bvh);
			sc = scenes::build_mixed_pile(sim);
			break;
		case 5: sc = scenes::build_tower(sim); break;
		default: sc = scenes::build_bounce(sim); break;
		}
	}
};

template <typename T, typename Q> int run(int scene) {
	const double dt = 1.0 / 64;
	const hop::simulator_config<T, Q> defaults;
	bool speculative = defaults.default_contact_mode == hop::contact_mode::speculative;
	bool coloured = defaults.contact_order == hop::solver_order::coloured;
	auto w = std::make_unique<world<T, Q>>(scene, speculative, coloured);

	InitWindow(1280, 720, "hop — scenes");
	SetTargetFPS(60);
	view::orbit cam;
	auto aim = [&] {
		cam.tz = scene_table[scene].look_z;
		cam.dist = scene_table[scene].dist;
	};
	aim();
	cam.pitch = 0.4f;

	bool paused = false;
	double behind = 0; // simulated time owed to the wall clock
	while (!WindowShouldClose()) {
		const float frame = std::min(GetFrameTime(), 0.1f);
		cam.update(frame);
		int rebuild = -1;
		for (int k = 0; k < scene_count; ++k)
			if (IsKeyPressed(KEY_ONE + k)) rebuild = k;
		if (IsKeyPressed(KEY_R)) rebuild = scene;
		if (IsKeyPressed(KEY_S)) { speculative = !speculative; rebuild = scene; }
		if (IsKeyPressed(KEY_O)) { coloured = !coloured; rebuild = scene; }
		if (rebuild >= 0) {
			scene = rebuild;
			w = std::make_unique<world<T, Q>>(scene, speculative, coloured);
			aim();
			behind = 0;
		}
		if (IsKeyPressed(KEY_SPACE)) paused = !paused;

		int steps = 0;
		if (!paused) {
			behind += frame;
			while (behind >= dt && steps < 8) {
				behind -= dt;
				++steps;
			}
			if (steps == 8) behind = 0; // too slow for real time: fall behind rather than spiral
		} else if (IsKeyPressed(KEY_ENTER))
			steps = 1;
		for (int i = 0; i < steps; ++i) {
			w->sim.update(scenes::num<T>(dt));
			w->time += dt;
		}

		BeginDrawing();
		ClearBackground({ 18, 18, 26, 255 });
		BeginMode3D(cam.camera());
		if (w->sc.first_dynamic == 0) // nothing fixed to see the bodies against
			DrawGrid(20, 1.0f);
		double energy = 0;
		int asleep = 0, dynamic = 0;
		const auto & bodies = w->sc.bodies;
		const double g = -ex::dbl(w->sim.get_config().gravity.z);
		for (const auto & s : bodies)
			if (!s->has_infinite_mass()) {
				++dynamic;
				if (!s->active()) ++asleep;
				energy += scenes::energy(*s, g);
			}
		view::draw_constraints(w->sim); // before draw_solids, or the see-through walls hide them
		view::draw_solids(bodies, [](const hop::solid<T, Q> & s) {
			return s.active() ? view::heat_color(view::fl(hop::length(s.get_velocity())), 6.0f) : GRAY;
		});
		EndMode3D();

		DrawText(TextFormat("%d  %s", scene + 1, scene_table[scene].name), 12, 12, 24, RAYWHITE);
		DrawText(TextFormat("%s   %s   %s", speculative ? "speculative" : "sweep_slide", coloured ? "coloured" : "sequential",
		                    ex::scalar_name<T, Q>()),
		         12, 42, 20, { 170, 170, 200, 255 });
		DrawText(TextFormat("t %.2f s   energy %.3f J   asleep %d / %d", w->time, energy, asleep, dynamic), 12, 68, 20,
		         GREEN);
		view::draw_footer(paused, "1-6: scene   S: contact mode   O: solver order   R: rebuild   Space: pause   Enter: step   "
		                          "drag/arrows: orbit   wheel/+-: zoom");
		EndDrawing();
	}
	CloseWindow();
	return 0;
}

} // namespace

int main(int argc, char ** argv) {
	const ex::scalar_pair kinds = ex::parse_scalars(argc, argv);
	int scene = 0;
	if (argc > 1) {
		scene = -1;
		for (int k = 0; k < scene_count; ++k)
			if (std::strcmp(argv[1], scene_table[k].name) == 0) scene = k;
		if (scene < 0) scene = std::atoi(argv[1]) - 1;
		if (scene < 0 || scene >= scene_count) {
			std::fprintf(stderr, "usage: demo_scenes [1-%d", scene_count);
			for (const auto & e : scene_table)
				std::fprintf(stderr, " | %s", e.name);
			std::fprintf(stderr, "] [scalar flags]\n");
			return 2;
		}
	}
	return ex::with_scalars(kinds, [&](auto t, auto q) {
		return run<typename decltype(t)::type, typename decltype(q)::type>(scene);
	});
}
