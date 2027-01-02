// gen_data.cpp: record a sphere bouncing in a 2D box (x-z plane) with hop.
// Each line of output: traj_id step x z vx vz   (state before step `step`)
// Usage: gen_data <mode> <n> <seed>
//   mode random : n random starts, 300 steps each (training data)
//   mode grid   : a grid of starts (drop height x throw speed), for the page
#include <hop/hop.h>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <memory>

using S = hop::simulator<float>;
using B = hop::solid<float>;

static const float R = 0.5f, HALF = 4.0f, DT = 1.0f / 60.0f;
static const int STEPS = 300;

static std::shared_ptr<B> wall(S & sim, hop::vec3<float> mn, hop::vec3<float> mx) {
	auto w = std::make_shared<B>();
	w->set_infinite_mass();
	w->set_coefficient_of_gravity(0.0f);
	hop::material<float> m; m.restitution = 1.0f; m.static_friction = 0; m.dynamic_friction = 0;
	w->set_material(m);
	w->add_shape(std::make_shared<hop::shape<float>>(hop::aa_box<float>(mn, mx)));
	w->set_position({0, 0, 0});
	sim.add_solid(w);
	return w;
}

static void run(int id, float x, float z, float vx, float vz) {
	hop::simulator_config<float> c;
	c.deactivate_count = 1 << 30; // never sleep: keep reporting state
	S sim(c);
	wall(sim, {-HALF - 1, -5, -1}, {HALF + 1, 5, 0});     // floor, top at z = 0
	wall(sim, {-HALF - 1, -5, 0}, {-HALF, 5, 20});         // left wall at x = -4
	wall(sim, {HALF, -5, 0}, {HALF + 1, 5, 20});           // right wall at x = +4
	auto b = std::make_shared<B>();
	b->set_mass(1.0f);
	hop::material<float> m; m.combine = hop::restitution_combine::minimum;
	m.restitution = 0.8f; m.static_friction = 0; m.dynamic_friction = 0;
	b->set_material(m);
	b->add_shape(std::make_shared<hop::shape<float>>(hop::sphere<float>(R)));
	b->set_position({x, 0, z});
	b->set_velocity({vx, 0, vz});
	sim.add_solid(b);
	for (int t = 0; t <= STEPS; ++t) {
		auto p = b->get_position(); auto v = b->get_velocity();
		printf("%d %d %.5f %.5f %.5f %.5f\n", id, t, p.x, p.z, v.x, v.z);
		if (t < STEPS) sim.update(DT);
	}
}

int main(int argc, char ** argv) {
	const char * mode = argc > 1 ? argv[1] : "random";
	int n = argc > 2 ? atoi(argv[2]) : 100;
	std::mt19937 rng(argc > 3 ? atoi(argv[3]) : 1);
	auto U = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); };
	if (!strcmp(mode, "random")) {
		for (int i = 0; i < n; ++i) run(i, U(-3.0f, 3.0f), U(0.8f, 6.0f), U(-5.0f, 5.0f), U(-3.0f, 5.0f));
	} else {
		// page grid: start at x = -2, height h, thrown right at speed s, slightly upward
		int id = 0;
		for (int hi = 0; hi < 6; ++hi)
			for (int si = 0; si < 6; ++si)
				run(id++, -2.0f, 1.0f + hi * 1.0f, si * 1.0f, 1.0f);
	}
}
