#pragma once

// demo_bounce's room on hop::lite: shared by the C64 program, its 6502 harness and the host
// tests, so all three run the same scene. The room is the one the web playground and the
// headless harnesses run (../bounce_room.h); what it asks for that lite hasn't got (spin,
// friction, the ropes' stiffness) lite ignores. Added here:
//   octahedron  a sphere reaching its vertices (exact against the walls; it is drawn as an
//               octahedron)
//   pad         a trigger in one floor corner

#include <hop/lite.h>

#include "../bounce_room.h"

namespace bounce {

// The C64 demo's number type and physics step: fixed8, which needs steps of 150 ms or
// less to stay stable for minutes, or (with -DBOUNCE_FIXED12) fixed12 at 200 ms.
#if defined(BOUNCE_FIXED12)
using demo_scalar = hop::fixed12;
constexpr int demo_tick_milli = 200;
constexpr char demo_scalar_name[] = "fixed12";
#else
using demo_scalar = hop::fixed8;
constexpr int demo_tick_milli = 150;
constexpr char demo_scalar_name[] = "fixed8";
#endif

// The moving bodies' and the pad's sizes in millimetres: half extents and radius, as
// lite's rounded boxes take them. For the renderer, which needs them at compile time: the
// moving bodies' own are the room's (test_lite checks that they agree).
struct size_mm {
	int16_t hx, hy, hz, r;
};
constexpr size_mm box_size { 500, 500, 500, 0 }, pendulum_size { 0, 0, 750, 400 }, leash_size { 900, 0, 0, 300 },
	octa_size { 0, 0, 0, 500 }, partner_size { 0, 0, 0, 400 }, bola_size { 0, 0, 0, 350 };
constexpr size_mm pad_size { 1100, 1100, 100, 0 };
constexpr int16_t pad_x = -1700, pad_y = -1700, pad_z = 100; // its center

template <typename T> struct scene {
	using simulator_t = hop::lite::simulator<T, 16, 8>;
	simulator_t sim;
	uint8_t box, pendulum, leash, octa, partner, bola_a, bola_b, pad;
	uint8_t first_wall;
	hop::vec3<T> pendulum_anchor, leash_anchor;
};

template <typename T> T m(int milli) { return hop::scalar_traits<T>::from_milli(milli); }
template <typename T> hop::vec3<T> mv(int x, int y, int z) { return { m<T>(x), m<T>(y), m<T>(z) }; }

template <typename T> void build(scene<T> & s) {
	using simulator_t = typename scene<T>::simulator_t;
	const auto room = scenes::build_bounce_room(s.sim, [](simulator_t & w, T r, const hop::vec3<T> & position, T mass) {
		return w.add_body(hop::rounded_box<T>::sphere(r), position, mass);
	});
	s.first_wall = room.wall[0];
	s.box = room.box;
	s.pendulum = room.pendulum;
	s.leash = room.leash;
	s.octa = room.octa;
	s.partner = room.partner;
	s.bola_a = room.bola_a;
	s.bola_b = room.bola_b;
	s.pendulum_anchor = s.sim.link_anchor(0); // the room's links in the order it adds them
	s.leash_anchor = s.sim.link_anchor(1);

	// Pressure pad: 2.2 m square, 20 cm tall, centered at (-1.7, -1.7).
	s.pad = s.sim.add_body(hop::rounded_box<T>::box(mv<T>(pad_size.hx, pad_size.hy, pad_size.hz)),
	                       mv<T>(pad_x, pad_y, pad_z),
	                       T {},
	                       hop::body_static | hop::body_trigger);
}

} // namespace bounce
