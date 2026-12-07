// demo_scenes.cpp — the shared scenes of examples/scenes.h, in a window.
//
// headless_fingerprint and headless_scalars measure these scenes across scalars,
// contact modes and solver orders without drawing them; this shows any one of them
// running, in any one of those settings:
//
//   1  bounce      demo_bounce's room: every shape, springs and ropes, elastic
//   2  tumble      boxes, spheres and capsules tumbling down a tilted floor
//   3  turntable   riders carried round by a spinning table (the table is drawn still:
//                  hop carries by its angular velocity, without turning it)
//   4  spinners    three free bodies spinning in zero gravity; the middle one flips
//   5  pile        216 boxes and spheres with friction settling and sleeping in a room
//
//   S : speculative <-> sweep_slide   O : coloured <-> sequential (both rebuild)
//   R : rebuild   Space : pause   Enter : one tick while paused
//   drag / arrows : orbit   wheel / +- : zoom
//
// It steps 1/64 s ticks in real time, as headless_fingerprint does. Bodies are
// coloured by speed, and grey once asleep.
//
// Usage: demo_scenes [1-5 | bounce | tumble | turntable | spinners | pile] [scalar flags]
// (--float, --fixed16, --rot-fixed16, ...: see example_common.h).

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <memory>
#include "example_common.h"
#include "scenes.h"
#include "viewer.h"

namespace {

const char * const scene_names[] = { "bounce", "tumble", "turntable", "spinners", "pile" };
constexpr int scene_count = 5;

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
		switch (scene) {
		case 1: sc = scenes::build_tumble(sim); break;
		case 2: sc = scenes::build_turntable(sim); break;
		case 3: sc = scenes::build_spinners(sim); break;
		case 4:
			sim.set_manager(&bvh);
			sc = scenes::build_mixed_pile(sim);
			break;
		default: sc = scenes::build_bounce(sim); break;
		}
	}
};

template <typename T, typename Q> int run(int scene) {
	const double dt = 1.0 / 64;
	hop::simulator<T, Q> defaults;
	bool speculative = defaults.get_config().default_contact_mode == hop::contact_mode::speculative;
	bool coloured = defaults.get_config().contact_order == hop::solver_order::coloured;
	auto w = std::make_unique<world<T, Q>>(scene, speculative, coloured);

	InitWindow(1280, 720, "hop — scenes");
	SetTargetFPS(60);
	view::orbit cam;
	auto aim = [&] {
		static const float look_z[] = { 3, 0.5f, 0, 3, 1.5f }, dist[] = { 14, 15, 15, 10, 15 };
		cam.tz = look_z[scene];
		cam.dist = dist[scene];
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
		if (scene == 3) // the spinners have nothing else to see them against
			DrawGrid(20, 1.0f);
		double energy = 0;
		int asleep = 0, dynamic = 0;
		const auto & bodies = w->sc.bodies;
		const double g = -view::fl(w->sim.get_gravity().z);
		for (size_t i = 0; i < bodies.size(); ++i) {
			const auto & s = *bodies[i];
			if (s.has_infinite_mass())
				continue;
			++dynamic;
			if (!s.active()) ++asleep;
			energy += scenes::energy(s, g);
			view::draw_solid(s, s.active() ? view::heat_color(view::fl(hop::length(s.get_velocity())), 6.0f) : GRAY);
		}
		for (const auto & s : bodies)
			if (s->has_infinite_mass())
				view::draw_solid(*s, view::fixed_color);
		EndMode3D();

		DrawText(TextFormat("%d  %s", scene + 1, scene_names[scene]), 12, 12, 24, RAYWHITE);
		DrawText(TextFormat("%s   %s   %s", speculative ? "speculative" : "sweep_slide", coloured ? "coloured" : "sequential",
		                    ex::scalar_name<T, Q>()),
		         12, 42, 20, { 170, 170, 200, 255 });
		DrawText(TextFormat("t %.2f s   energy %.3f J   asleep %d / %d", w->time, energy, asleep, dynamic), 12, 68, 20,
		         GREEN);
		if (paused)
			DrawText("PAUSED", 580, 330, 40, { 255, 220, 60, 220 });
		DrawText("1-5: scene   S: contact mode   O: solver order   R: rebuild   Space: pause   Enter: step   drag/arrows: "
		         "orbit   wheel/+-: zoom",
		         12, 694, 16, { 120, 120, 150, 255 });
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
			if (std::strcmp(argv[1], scene_names[k]) == 0) scene = k;
		if (scene < 0) scene = std::atoi(argv[1]) - 1;
		if (scene < 0 || scene >= scene_count) {
			std::fprintf(stderr, "usage: demo_scenes [1-5 | bounce | tumble | turntable | spinners | pile] [scalar flags]\n");
			return 2;
		}
	}
	return ex::with_scalars(kinds, [&](auto t, auto q) {
		return run<typename decltype(t)::type, typename decltype(q)::type>(scene);
	});
}
