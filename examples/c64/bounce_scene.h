#pragma once

// demo_bounce's room, built for hop::lite: shared by the C64 program, its 6502
// harness and the host tests, so all three run the same scene.
//
// The full demo's bodies, as lite rounded boxes (no rotation, so nothing tumbles):
//   box            1×1×1 box
//   pendulum       capsule along z on a spring from the ceiling
//   leash          capsule along x on a rope from the ceiling (lite ropes are hard
//                  limits; the full demo's are stiff springs)
//   octahedron     a sphere reaching its vertices (exact against the walls; it is
//                  drawn as an octahedron), on a spring to...
//   partner        a sphere
//   bola a, bola b two spheres tied by a rope
// and a trigger pad in one floor corner.

#include <hop/lite.h>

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
// lite's rounded boxes take them.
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
	using namespace hop::lite;
	using C = hop::rounded_box<T>;
	auto & w = s.sim;
	const T one = hop::scalar_traits<T>::one();

	// The room: 6×6×6, floor at z = 0, walls a metre thick.
	s.first_wall = w.add_static_box(mv<T>(-3000, -3000, -1000), mv<T>(3000, 3000, 0));    // floor
	w.add_static_box(mv<T>(-3000, -3000, 6000), mv<T>(3000, 3000, 7000));                // ceiling
	w.add_static_box(mv<T>(-4000, -3000, 0), mv<T>(-3000, 3000, 6000));                  // -x
	w.add_static_box(mv<T>(3000, -3000, 0), mv<T>(4000, 3000, 6000));                    // +x
	w.add_static_box(mv<T>(-3000, -4000, 0), mv<T>(3000, -3000, 6000));                  // -y
	w.add_static_box(mv<T>(-3000, 3000, 0), mv<T>(3000, 4000, 6000));                    // +y

	// Pressure pad: 2.2 m square, 20 cm tall, centered at (-1.7, -1.7).
	s.pad = w.add_body(C::box(mv<T>(pad_size.hx, pad_size.hy, pad_size.hz)), mv<T>(pad_x, pad_y, pad_z), T {}, body_static | body_trigger);

	s.box = w.add_body(C::box(mv<T>(box_size.hx, box_size.hy, box_size.hz)), mv<T>(1000, 0, 4000), one);
	w.set_velocity(s.box, mv<T>(3000, -2000, 0));

	s.pendulum = w.add_body(C::capsule(2, m<T>(pendulum_size.hz), m<T>(pendulum_size.r)), mv<T>(2000, 0, 3000), one);
	w.set_velocity(s.pendulum, mv<T>(-2000, 1000, 0));
	s.pendulum_anchor = mv<T>(1500, 0, 6000);
	w.add_anchor_spring(s.pendulum, s.pendulum_anchor, m<T>(2000), m<T>(6000));

	s.leash = w.add_body(C::capsule(0, m<T>(leash_size.hx), m<T>(leash_size.r)), mv<T>(-2000, -1000, 2000), one);
	w.set_velocity(s.leash, mv<T>(1000, 2000, 3000));
	s.leash_anchor = mv<T>(-1500, -1000, 6000);
	w.add_anchor_rope(s.leash, s.leash_anchor, m<T>(3000));

	s.octa = w.add_body(C::sphere(m<T>(octa_size.r)), mv<T>(-1000, 1000, 5000), one);
	w.set_velocity(s.octa, mv<T>(2000, -1000, 0));
	s.partner = w.add_body(C::sphere(m<T>(partner_size.r)), mv<T>(500, 1000, 5000), one);
	w.set_velocity(s.partner, mv<T>(-1000, 2000, 1000));
	w.add_spring(s.octa, s.partner, m<T>(1500), m<T>(8000));

	s.bola_a = w.add_body(C::sphere(m<T>(bola_size.r)), mv<T>(1000, 2000, 2000), one);
	w.set_velocity(s.bola_a, mv<T>(3000, -2000, 2000));
	s.bola_b = w.add_body(C::sphere(m<T>(bola_size.r)), mv<T>(2000, 1500, 2000), one);
	w.set_velocity(s.bola_b, mv<T>(-2000, 3000, 1000));
	w.add_rope(s.bola_a, s.bola_b, m<T>(1400));
}

} // namespace bounce
