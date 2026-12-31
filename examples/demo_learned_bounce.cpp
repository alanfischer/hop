// demo_learned_bounce.cpp — one sphere bouncing in a box, stepped by hop::simulator and
// by hop::learned::simulator (a neural net trained on hop's own steps of this scene).
//
// The scene is built once, by make_scene, against either simulator: the same solids,
// materials and update(dt) calls. It needs no window and no raylib.
//
//   demo_learned_bounce <weights.mlp>                  table: both sims, from a grid of throws
//   demo_learned_bounce <weights.mlp> --csv h s        both trajectories of one throw as CSV:
//                                                      dropped from height h, thrown at s m/s
//
// The net was trained on this exact scene (floor z = 0, walls x = ±4, sphere r = 0.5,
// restitution 0.8, no friction, 1/60 s ticks); see include/hop/learned.h for what it
// can and cannot do.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <hop/hop.h>
#include <hop/learned.h>
#include <memory>

using solid_ptr = std::shared_ptr<hop::solid<float>>;

static const float radius = 0.5f, half = 4.0f, dt = 1.0f / 60.0f;
static const int ticks = 300;

template <typename Sim> static void add_wall(Sim & sim, hop::vec3<float> mn, hop::vec3<float> mx) {
	auto w = std::make_shared<hop::solid<float>>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(0.0f);
	hop::material<float> m;
	m.restitution = 1.0f;
	m.static_friction = m.dynamic_friction = 0;
	w->set_material(m);
	w->add_shape(std::make_shared<hop::shape<float>>(hop::aa_box<float>(mn, mx)));
	w->set_position({});
	sim.add_solid(w);
}

// The box and the ball, for either simulator. Returns the ball.
template <typename Sim> static solid_ptr make_scene(Sim & sim, hop::vec3<float> pos, hop::vec3<float> vel) {
	auto config = sim.get_config();
	config.deactivate_count = 1 << 30; // never sleep, as in the training data
	sim.set_config(config);
	add_wall(sim, {-half - 1, -5, -1}, {half + 1, 5, 0}); // floor, top at z = 0
	add_wall(sim, {-half - 1, -5, 0}, {-half, 5, 20});    // left wall
	add_wall(sim, {half, -5, 0}, {half + 1, 5, 20});      // right wall
	auto ball = std::make_shared<hop::solid<float>>();
	ball->set_mass(1.0f);
	hop::material<float> m;
	m.combine = hop::restitution_combine::minimum;
	m.restitution = 0.8f;
	m.static_friction = m.dynamic_friction = 0;
	ball->set_material(m);
	ball->add_shape(std::make_shared<hop::shape<float>>(hop::sphere<float>(radius)));
	ball->set_position(pos);
	ball->set_velocity(vel);
	sim.add_solid(ball);
	return ball;
}

int main(int argc, char ** argv) {
	if (argc < 2) {
		std::fprintf(stderr, "usage: %s <weights.mlp> [--csv height speed]\n", argv[0]);
		return 1;
	}
	auto net = std::make_shared<hop::learned::mlp<float>>();
	std::ifstream file(argv[1]);
	if (!file || !hop::learned::load_mlp(file, *net)) {
		std::fprintf(stderr, "could not read weights from %s\n", argv[1]);
		return 1;
	}

	// One throw from x = -2, slightly upward, stepped by both simulators.
	auto throw_both = [&](float h, float s, auto && per_tick) {
		hop::simulator<float> real;
		hop::learned::simulator<float> learned(net);
		auto a = make_scene(real, {-2, 0, h}, {s, 0, 1});
		auto b = make_scene(learned, {-2, 0, h}, {s, 0, 1});
		for (int t = 0; t <= ticks; ++t) {
			per_tick(t, a->get_position(), b->get_position());
			real.update(dt);
			learned.update(dt);
		}
	};

	if (argc >= 5 && !std::strcmp(argv[2], "--csv")) {
		std::printf("t,hop_x,hop_z,net_x,net_z\n");
		throw_both(float(std::atof(argv[3])), float(std::atof(argv[4])), [](int t, auto p, auto q) {
			std::printf("%.4f,%.4f,%.4f,%.4f,%.4f\n", t * dt, p.x, p.z, q.x, q.z);
		});
		return 0;
	}

	std::printf("distance between hop's ball and the net's ball (m)\n");
	std::printf("height speed    0.5 s   1 s     2 s     5 s\n");
	for (int hi = 1; hi <= 6; hi += 1)
		for (int si = 0; si <= 5; si += 5) {
			float at[4] = {};
			throw_both(float(hi), float(si), [&](int t, auto p, auto q) {
				const float d = std::sqrt((p.x - q.x) * (p.x - q.x) + (p.z - q.z) * (p.z - q.z));
				if (t == 30) at[0] = d;
				if (t == 60) at[1] = d;
				if (t == 120) at[2] = d;
				if (t == 300) at[3] = d;
			});
			std::printf("%4d m %3d m/s  %6.2f  %6.2f  %6.2f  %6.2f\n", hi, si, at[0], at[1], at[2], at[3]);
		}
	return 0;
}
