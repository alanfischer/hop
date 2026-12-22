// bounce_room.h — demo_bounce's room, one scene for both simulators: the web playground and
// the headless harnesses run it on hop::simulator (scenes::build_bounce), and the playground,
// the C64 (examples/c64/bounce_scene.h) and the tests on hop::lite::simulator.
//
// It keeps to the calls the two share, and those of hop's that lite ignores (hop/lite.h lists
// them), and includes neither: no heap, no containers, so that it builds for the 6502.

#pragma once

#include <cstdint>
#include <hop/body_flags.h>
#include <hop/material.h>
#include <hop/math/rounded_box.h>
#include <hop/math/vec3.h>

#include "num.h"

namespace scenes {

template <typename Sim> struct bounce_room {
	using body = typename Sim::solid_ptr;
	static constexpr int n_walls = 6, n_moving = 7;
	body wall[n_walls]; // floor, ceiling, -x, +x, -y, +y
	body box, pendulum, leash, octa, partner, bola_a, bola_b;
	body pad; // a trigger: ask sim.touched(room.pad, body) after an update
};

// Six walls, a tumbling box, two capsules on a spring and a rope, an octahedron sprung to a
// sphere, and a roped bola. Elastic. And a pressure pad in one floor corner, which they pass
// through.
//
// add_octahedron(sim, r, position, mass) adds a body that reaches r from its centre and gives
// its solid_ptr: the one shape lite hasn't got, and the 6502 has no std::vector to make it of.
template <typename Sim, typename Octahedron> bounce_room<Sim> build_bounce_room(Sim & sim, Octahedron add_octahedron) {
	using T = typename Sim::scalar_type;
	using solid_ptr = typename Sim::solid_ptr;
	using shape = hop::rounded_box<T>;
	using ex::num;
	const T one = hop::scalar_traits<T>::one();
	auto v3 = [](double x, double y, double z) { return ex::vec<T>(x, y, z); };
	bounce_room<Sim> room;

	auto config = sim.get_config();
	config.gravity = v3(0, 0, -9.81);
	sim.set_config(config);

	auto wall = [&](int i, hop::vec3<T> half, hop::vec3<T> pos) {
		hop::material<T> m;
		m.restitution = one;
		room.wall[i] = sim.add_body(shape::box(half), pos, T {}, hop::body_static);
		room.wall[i]->set_material(m);
	};
	wall(0, v3(3, 3, 0.5), v3(0, 0, -0.5));
	wall(1, v3(3, 3, 0.5), v3(0, 0, 6.5));
	wall(2, v3(0.5, 3, 3), v3(-3.5, 0, 3));
	wall(3, v3(0.5, 3, 3), v3(3.5, 0, 3));
	wall(4, v3(3, 0.5, 3), v3(0, -3.5, 3));
	wall(5, v3(3, 0.5, 3), v3(0, 3.5, 3));

	// add_body's surface is what the moving bodies want: restitution 1, no friction.
	auto setup = [&](solid_ptr b, hop::vec3<T> inertia, hop::vec3<T> vel) {
		b->set_inertia(inertia);
		b->set_velocity(vel);
		return b;
	};
	auto body = [&](shape s, hop::vec3<T> inertia, hop::vec3<T> pos, hop::vec3<T> vel) {
		return setup(sim.add_body(s, pos, one), inertia, vel);
	};
	room.box = body(shape::box(v3(0.5, 0.5, 0.5)), v3(0.167, 0.167, 0.167), v3(1, 0, 4), v3(3, -2, 0));
	room.pendulum = body(shape::capsule(2, num<T>(0.75), num<T>(0.4)), v3(0.5, 0.5, 0.1), v3(2, 0, 3), v3(-2, 1, 0));
	sim.add_anchor_spring(room.pendulum, v3(1.5, 0, 6), num<T>(2), num<T>(6));
	room.leash = body(shape::capsule(0, num<T>(0.9), num<T>(0.3)), v3(0.1, 0.5, 0.5), v3(-2, -1, 2), v3(1, 2, 3));
	sim.add_anchor_rope(room.leash, v3(-1.5, -1, 6), num<T>(3), num<T>(20));
	room.octa = setup(add_octahedron(sim, num<T>(0.5), v3(-1, 1, 5), one), v3(0.1, 0.1, 0.1), v3(2, -1, 0));
	room.partner = body(shape::sphere(num<T>(0.4)), v3(0.064, 0.064, 0.064), v3(0.5, 1, 5), v3(-1, 2, 1));
	sim.add_spring(room.octa, room.partner, num<T>(1.5), num<T>(8));
	room.bola_a = body(shape::sphere(num<T>(0.35)), v3(0.049, 0.049, 0.049), v3(1, 2, 2), v3(3, -2, 2));
	room.bola_b = body(shape::sphere(num<T>(0.35)), v3(0.049, 0.049, 0.049), v3(2, 1.5, 2), v3(-2, 3, 1));
	sim.add_rope(room.bola_a, room.bola_b, num<T>(1.4), num<T>(25));
	// 2.2 m square and 20 cm tall. Last, so the bodies' order is the same without it.
	room.pad = sim.add_body(shape::box(v3(1.1, 1.1, 0.1)), v3(-1.7, -1.7, 0.1), T {}, hop::body_static | hop::body_trigger);
	return room;
}

} // namespace scenes
