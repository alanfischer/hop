// scenes.h — render-free scene builders shared by the web demo, demo_scenes and the
// headless harnesses.
//
// Each builder fills a simulator and returns the bodies worth drawing, so a
// front end (three.js, raylib, a headless hash) needs nothing scene-specific
// beyond the shapes it reads back from the solids.

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <hop/hop.h>
#include <memory>
#include <vector>

#include "example_common.h"

namespace scenes {

using ex::num;

template <typename T> hop::vec3<T> v3(double x, double y, double z) { return ex::vec<T>(x, y, z); }

// FNV-1a, for hashing a run's state bit for bit.
inline constexpr uint64_t fnv_basis = 1469598103934665603ull;
inline uint64_t fnv(uint64_t h, const void * p, size_t n) {
	auto * b = static_cast<const unsigned char *>(p);
	for (size_t i = 0; i < n; ++i) {
		h ^= b[i];
		h *= 1099511628211ull;
	}
	return h;
}

// A solid's position, velocity, orientation and spin, into h.
template <typename S> uint64_t hash_state(uint64_t h, const S & s) {
	h = fnv(h, &s.get_position(), sizeof(s.get_position()));
	h = fnv(h, &s.get_velocity(), sizeof(s.get_velocity()));
	h = fnv(h, &s.get_orientation_quat(), sizeof(s.get_orientation_quat()));
	return fnv(h, &s.get_angular_velocity(), sizeof(s.get_angular_velocity()));
}

template <typename Sim> struct scene {
	using solid_t = typename Sim::solid_class;
	std::vector<std::shared_ptr<solid_t>> bodies; // every solid, statics first
	int first_dynamic = 0;
};

template <typename Sim, typename T>
std::shared_ptr<typename Sim::solid_class> add_static_box(Sim & sim, scene<Sim> & sc, const hop::vec3<T> & half,
                                                          const hop::vec3<T> & pos, T restitution) {
	auto s = std::make_shared<typename Sim::solid_class>();
	s->set_infinite_mass();
	s->set_coefficient_of_gravity(T {});
	auto m = s->get_material();
	m.restitution = restitution;
	s->set_material(m);
	hop::vec3<T> lo(-half.x, -half.y, -half.z);
	s->add_shape(std::make_shared<typename Sim::shape_class>(hop::aa_box<T>(lo, half)));
	s->set_position(pos);
	sim.add_solid(s);
	sc.bodies.push_back(s);
	return s;
}

// A regular octahedron, vertex distance r from its center.
template <typename T> hop::convex_solid<T> make_octahedron(T r) {
	using tr = hop::scalar_traits<T>;
	hop::convex_solid<T> cs;
	T n = tr::one() / tr::sqrt(tr::from_int(3));
	T d = r * n;
	for (int sx = 1; sx >= -1; sx -= 2)
		for (int sy = 1; sy >= -1; sy -= 2)
			for (int sz = 1; sz >= -1; sz -= 2)
				cs.planes.push_back({ { n * sx, n * sy, n * sz }, d });
	return cs;
}

// demo_bounce's room: six walls, a tumbling box, two capsules on a spring and a
// rope, an octahedron sprung to a sphere, and a roped bola. Elastic, frictionless.
template <typename Sim> scene<Sim> build_bounce(Sim & sim) {
	using T = typename Sim::scalar_type;
	using tr = hop::scalar_traits<T>;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	using constraint_t = typename Sim::constraint_class;
	scene<Sim> sc;
	{ auto cfg = sim.get_config(); cfg.gravity = v3<T>(0, 0, -9.81); sim.set_config(cfg); }

	const T one = tr::one();
	add_static_box(sim, sc, v3<T>(3, 3, 0.5), v3<T>(0, 0, -0.5), one);
	add_static_box(sim, sc, v3<T>(3, 3, 0.5), v3<T>(0, 0, 6.5), one);
	add_static_box(sim, sc, v3<T>(0.5, 3, 3), v3<T>(-3.5, 0, 3), one);
	add_static_box(sim, sc, v3<T>(0.5, 3, 3), v3<T>(3.5, 0, 3), one);
	add_static_box(sim, sc, v3<T>(3, 0.5, 3), v3<T>(0, -3.5, 3), one);
	add_static_box(sim, sc, v3<T>(3, 0.5, 3), v3<T>(0, 3.5, 3), one);
	sc.first_dynamic = static_cast<int>(sc.bodies.size());

	auto body = [&](auto shape, hop::vec3<T> inertia, hop::vec3<T> pos, hop::vec3<T> vel) {
		auto s = std::make_shared<solid_t>();
		s->set_mass(one);
		auto m = s->get_material();
		m.restitution = one;
		m.combine = hop::restitution_combine::minimum;
		m.static_friction = T {};
		m.dynamic_friction = T {};
		s->set_material(m);
		s->add_shape(std::make_shared<shape_t>(shape));
		s->set_inertia(inertia);
		s->set_position(pos);
		s->set_velocity(vel);
		sim.add_solid(s);
		sc.bodies.push_back(s);
		return s;
	};
	// b is the other solid, or a fixed point in the world.
	auto link = [&](auto a, auto b, typename constraint_t::type type, double rest, double k) {
		auto c = std::make_shared<constraint_t>(a, b);
		c->set_type(type);
		c->set_rest_length(num<T>(rest));
		c->set_spring_constant(num<T>(k));
		c->set_damping_constant(T {});
		sim.add_constraint(c);
	};

	body(hop::aa_box<T>(v3<T>(-0.5, -0.5, -0.5), v3<T>(0.5, 0.5, 0.5)), v3<T>(0.167, 0.167, 0.167), v3<T>(1, 0, 4), v3<T>(3, -2, 0));
	auto pendulum = body(hop::capsule<T>(v3<T>(0, 0, -0.75), v3<T>(0, 0, 1.5), num<T>(0.4)), v3<T>(0.5, 0.5, 0.1), v3<T>(2, 0, 3), v3<T>(-2, 1, 0));
	link(pendulum, v3<T>(1.5, 0, 6), constraint_t::type::spring, 2, 6);
	auto leash = body(hop::capsule<T>(v3<T>(-0.9, 0, 0), v3<T>(1.8, 0, 0), num<T>(0.3)), v3<T>(0.1, 0.5, 0.5), v3<T>(-2, -1, 2), v3<T>(1, 2, 3));
	link(leash, v3<T>(-1.5, -1, 6), constraint_t::type::rope, 3, 20);
	auto octa = body(make_octahedron<T>(num<T>(0.5)), v3<T>(0.1, 0.1, 0.1), v3<T>(-1, 1, 5), v3<T>(2, -1, 0));
	auto sphere = body(hop::sphere<T>(num<T>(0.4)), v3<T>(0.064, 0.064, 0.064), v3<T>(0.5, 1, 5), v3<T>(-1, 2, 1));
	link(octa, sphere, constraint_t::type::spring, 1.5, 8);
	auto bola_a = body(hop::sphere<T>(num<T>(0.35)), v3<T>(0.049, 0.049, 0.049), v3<T>(1, 2, 2), v3<T>(3, -2, 2));
	auto bola_b = body(hop::sphere<T>(num<T>(0.35)), v3<T>(0.049, 0.049, 0.049), v3<T>(2, 1.5, 2), v3<T>(-2, 3, 1));
	link(bola_a, bola_b, constraint_t::type::rope, 1.4, 25);
	return sc;
}

// Boxes, spheres and capsules dropped with spin onto a floor tilted 12° about x,
// with friction: they tumble, roll and settle. Exercises oriented statics, the
// manifold, friction and angular impulses together.
template <typename Sim> scene<Sim> build_tumble(Sim & sim) {
	using T = typename Sim::scalar_type;
	using R = typename Sim::rotation_type;
	using tr = hop::scalar_traits<T>;
	using rtr = hop::scalar_traits<R>;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	{ auto cfg = sim.get_config(); cfg.gravity = v3<T>(0, 0, -9.81); sim.set_config(cfg); }

	auto floor = add_static_box(sim, sc, v3<T>(4, 4, 0.5), v3<T>(0, 0, -0.5), num<T>(0.3));
	hop::quat<R> tilt;
	hop::set_quat_from_axis_angle(tilt, hop::vec3<R>(rtr::one(), R {}, R {}), num<R>(0.21));
	floor->set_orientation_from_quat(tilt);
	// A trough to catch what rolls off: a lip along the low end and walls round it.
	add_static_box(sim, sc, v3<T>(4.6, 0.3, 1), v3<T>(0, -4.3, 0), num<T>(0.3));
	add_static_box(sim, sc, v3<T>(4.6, 0.3, 1.5), v3<T>(0, 4.3, 1.2), num<T>(0.3));
	add_static_box(sim, sc, v3<T>(0.3, 4.6, 1.5), v3<T>(-4.3, 0, 0.5), num<T>(0.3));
	add_static_box(sim, sc, v3<T>(0.3, 4.6, 1.5), v3<T>(4.3, 0, 0.5), num<T>(0.3));
	add_static_box(sim, sc, v3<T>(4.6, 4.6, 0.3), v3<T>(0, 0, -1.6), num<T>(0.3));
	sc.first_dynamic = static_cast<int>(sc.bodies.size());

	for (int i = 0; i < 6; ++i) {
		auto s = std::make_shared<solid_t>();
		s->set_mass(tr::one());
		auto m = s->get_material();
		m.restitution = num<T>(0.3);
		m.static_friction = num<T>(0.6);
		m.dynamic_friction = num<T>(0.4);
		s->set_material(m);
		const double x = -2.5 + i;
		const int kind = i % 3;
		if (kind == 0) {
			s->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(v3<T>(-0.4, -0.4, -0.4), v3<T>(0.4, 0.4, 0.4))));
			s->set_inertia(v3<T>(0.107, 0.107, 0.107));
		} else if (kind == 1) {
			s->add_shape(std::make_shared<shape_t>(hop::sphere<T>(num<T>(0.4))));
			s->set_inertia(v3<T>(0.064, 0.064, 0.064));
		} else {
			s->add_shape(std::make_shared<shape_t>(hop::capsule<T>(v3<T>(-0.5, 0, 0), v3<T>(1, 0, 0), num<T>(0.25))));
			s->set_inertia(v3<T>(0.03, 0.12, 0.12));
		}
		s->set_position(v3<T>(x, 1.5 + 0.3 * (i % 2), 2 + 0.6 * i));
		s->set_velocity(v3<T>(0.3 * (i % 2 ? 1 : -1), -0.5, 0));
		s->set_angular_velocity(v3<R>(1.5 - 0.5 * i, 0.8, 2 - 0.7 * i));
		sim.add_solid(s);
		sc.bodies.push_back(s);
	}
	return sc;
}

// A kinematic turntable spinning at 1 rad/s with riders: friction carries them
// round, and the ones near the rim slide off. Exercises angular carry.
template <typename Sim> scene<Sim> build_turntable(Sim & sim) {
	using T = typename Sim::scalar_type;
	using R = typename Sim::rotation_type;
	using tr = hop::scalar_traits<T>;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	{ auto cfg = sim.get_config(); cfg.gravity = v3<T>(0, 0, -9.81); sim.set_config(cfg); }

	// A walled pit round the table catches what it flings off.
	add_static_box(sim, sc, v3<T>(5, 5, 0.5), v3<T>(0, 0, -1.5), num<T>(0.2));
	add_static_box(sim, sc, v3<T>(0.5, 5, 1), v3<T>(-5.5, 0, -0.5), num<T>(0.2));
	add_static_box(sim, sc, v3<T>(0.5, 5, 1), v3<T>(5.5, 0, -0.5), num<T>(0.2));
	add_static_box(sim, sc, v3<T>(6, 0.5, 1), v3<T>(0, -5.5, -0.5), num<T>(0.2));
	add_static_box(sim, sc, v3<T>(6, 0.5, 1), v3<T>(0, 5.5, -0.5), num<T>(0.2));
	auto table = std::make_shared<solid_t>();
	table->set_infinite_mass();
	table->set_coefficient_of_gravity(T {});
	auto tm = table->get_material();
	tm.static_friction = num<T>(0.8);
	tm.dynamic_friction = num<T>(0.6);
	table->set_material(tm);
	table->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(v3<T>(-3, -3, -0.25), v3<T>(3, 3, 0.25))));
	table->set_position(v3<T>(0, 0, -0.25));
	table->set_angular_velocity(v3<R>(0, 0, 1));
	sim.add_solid(table);
	sc.bodies.push_back(table);
	sc.first_dynamic = static_cast<int>(sc.bodies.size());

	for (int i = 0; i < 5; ++i) {
		auto s = std::make_shared<solid_t>();
		s->set_mass(tr::one());
		auto m = s->get_material();
		m.restitution = num<T>(0.1);
		m.static_friction = num<T>(0.7);
		m.dynamic_friction = num<T>(0.5);
		s->set_material(m);
		if (i % 2 == 0) {
			s->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(v3<T>(-0.3, -0.3, -0.3), v3<T>(0.3, 0.3, 0.3))));
			s->set_inertia(v3<T>(0.06, 0.06, 0.06));
		} else {
			s->add_shape(std::make_shared<shape_t>(hop::sphere<T>(num<T>(0.3))));
			s->set_inertia(v3<T>(0.036, 0.036, 0.036));
		}
		s->set_position(v3<T>(0.5 + 0.5 * i, 0, 0.35));
		sim.add_solid(s);
		sc.bodies.push_back(s);
	}
	return sc;
}

// Zero gravity, no contacts: three bodies spinning free, the cleanest test of the
// rotation scalar. A cube spun about a tilted axis turns steadily; a T-handle spun
// about its intermediate axis (with a nudge) flips end over end every few seconds,
// the Dzhanibekov effect, which is exquisitely sensitive to rounding; a rod spun
// about its long axis with a slight wobble precesses.
template <typename Sim> scene<Sim> build_spinners(Sim & sim) {
	using R = typename Sim::rotation_type;
	using T = typename Sim::scalar_type;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	{ auto cfg = sim.get_config(); cfg.gravity = hop::vec3<T>(); sim.set_config(cfg); }
	auto spinner = [&](hop::vec3<T> half, hop::vec3<T> pos, hop::vec3<R> w) {
		auto s = std::make_shared<solid_t>();
		s->set_mass(hop::scalar_traits<T>::one());
		hop::vec3<T> lo(-half.x, -half.y, -half.z);
		s->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(lo, half)));
		// A solid box's principal inertia, m = 1: (b² + c²)/12 on full lengths = (h_b² + h_c²)/3.
		const T third = hop::scalar_traits<T>::third();
		s->set_inertia(hop::vec3<T>((half.y * half.y + half.z * half.z) * third, (half.x * half.x + half.z * half.z) * third,
		                            (half.x * half.x + half.y * half.y) * third));
		s->set_position(pos);
		s->set_angular_velocity(w);
		sim.add_solid(s);
		sc.bodies.push_back(s);
	};
	spinner(v3<T>(0.5, 0.5, 0.5), v3<T>(-2.6, 0, 3), v3<R>(0.96, 1.2, 1.28));
	spinner(v3<T>(0.15, 0.6, 0.35), v3<T>(0, 0, 3), v3<R>(0.02, 0, 3)); // intermediate axis: z
	spinner(v3<T>(0.12, 0.12, 0.9), v3<T>(2.6, 0, 3), v3<R>(0.15, 0, 4));
	return sc;
}

// A resting pile of boxes, bench/main.cpp's pile scene: side x side x layers boxes of
// 0.4 m (mass 1, inertia 0.027, restitution 0) on a 0.41 m lattice, 0.43 m between
// layers, on a static floor box floor_half m from its centre to each side. Every box is
// free to turn, so every contact takes the solver's rotating path, mostly as four-point
// manifolds. The caller sets gravity and the config.
template <typename Sim> scene<Sim> build_box_pile(Sim & sim, int side, int layers, int floor_half) {
	using T = typename Sim::scalar_type;
	using tr = hop::scalar_traits<T>;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	auto floor = std::make_shared<solid_t>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(T {});
	floor->set_position({ T {}, T {}, -tr::half() });
	const T f = tr::from_int(floor_half);
	floor->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(-f, -f, -tr::half(), f, f, tr::half())));
	sim.add_solid(floor);
	sc.bodies.push_back(floor);
	sc.first_dynamic = 1;
	for (int L = 0; L < layers; ++L)
		for (int i = 0; i < side; ++i)
			for (int j = 0; j < side; ++j) {
				auto b = std::make_shared<solid_t>();
				b->set_mass(tr::one());
				b->set_inertia({ tr::from_milli(27), tr::from_milli(27), tr::from_milli(27) });
				hop::material<T> m;
				m.restitution = T {};
				b->set_material(m);
				b->set_position({ tr::from_milli(410 * (i - side / 2)), tr::from_milli(410 * (j - side / 2)),
				                  tr::from_milli(210 + 430 * L) });
				b->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(tr::from_milli(200))));
				sim.add_solid(b);
				sc.bodies.push_back(b);
			}
	return sc;
}

// headless_fingerprint's pile: 216 spheres and boxes with friction dropped into a small
// room, where they stack, roll and sleep. Every third body is a box; of the spheres,
// half turn and half don't. Exercises the stacking solver, shock propagation, friction
// rows on rotating boxes, and sleep. The caller sets the manager and config.
template <typename Sim> scene<Sim> build_mixed_pile(Sim & sim) {
	using T = typename Sim::scalar_type;
	using tr = hop::scalar_traits<T>;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	const T r = num<T>(0.0);
	add_static_box(sim, sc, v3<T>(4, 4, 0.5), v3<T>(0, 0, -0.5), r);
	add_static_box(sim, sc, v3<T>(0.5, 4, 4), v3<T>(-4.5, 0, 3), r);
	add_static_box(sim, sc, v3<T>(0.5, 4, 4), v3<T>(4.5, 0, 3), r);
	add_static_box(sim, sc, v3<T>(4, 0.5, 4), v3<T>(0, -4.5, 3), r);
	add_static_box(sim, sc, v3<T>(4, 0.5, 4), v3<T>(0, 4.5, 3), r);
	sc.first_dynamic = static_cast<int>(sc.bodies.size());
	int n = 0;
	for (int z = 0; z < 6; ++z)
		for (int y = 0; y < 6; ++y)
			for (int x = 0; x < 6; ++x, ++n) {
				auto s = std::make_shared<solid_t>();
				s->set_mass(tr::one());
				hop::material<T> m;
				m.restitution = num<T>(0.3);
				m.static_friction = num<T>(0.5);
				m.dynamic_friction = num<T>(0.4);
				s->set_material(m);
				if (n % 3 == 0) {
					const T h = num<T>(0.3);
					s->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(hop::vec3<T>(-h, -h, -h), hop::vec3<T>(h, h, h))));
					s->set_inertia(v3<T>(0.06, 0.06, 0.06));
				} else {
					s->add_shape(std::make_shared<shape_t>(hop::sphere<T>(hop::vec3<T>(), num<T>(0.3))));
					if (n % 3 == 1) s->set_inertia(v3<T>(0.036, 0.036, 0.036));
				}
				s->set_position(v3<T>(-2.5 + x * 0.9 + (z % 2) * 0.1, -2.5 + y * 0.9, 1 + z * 0.9));
				s->set_velocity(v3<T>(((n * 7) % 5 - 2) * 0.3, ((n * 3) % 5 - 2) * 0.3, 0));
				sim.add_solid(s);
				sc.bodies.push_back(s);
			}
	return sc;
}

// A Jenga-style tower: `layers` layers of three planks (1.5 x 0.5 x 0.3 m, mass 1),
// each layer turned a quarter turn from the one below, on a floor 12 m from its centre
// to each side, with friction. Pull a plank out, or knock it down. The planks start a
// millimetre apart, so nothing begins in contact. The caller sets the config.
template <typename Sim> scene<Sim> build_tower(Sim & sim, int layers = 13) {
	using T = typename Sim::scalar_type;
	using solid_t = typename Sim::solid_class;
	using shape_t = typename Sim::shape_class;
	scene<Sim> sc;
	{ auto cfg = sim.get_config(); cfg.gravity = v3<T>(0, 0, -9.81); sim.set_config(cfg); }
	add_static_box(sim, sc, v3<T>(12, 12, 0.5), v3<T>(0, 0, -0.5), num<T>(0.1));
	sc.first_dynamic = static_cast<int>(sc.bodies.size());
	const double len = 1.5, wide = 0.5, thick = 0.3, gap = 0.001;
	hop::material<T> m;
	m.restitution = num<T>(0.1);
	m.static_friction = num<T>(0.6);
	m.dynamic_friction = num<T>(0.5);
	for (int L = 0; L < layers; ++L) {
		const bool along_x = L % 2 == 0;
		for (int i = -1; i <= 1; ++i) {
			auto s = std::make_shared<solid_t>();
			s->set_mass(hop::scalar_traits<T>::one());
			s->set_material(m);
			const double hx = (along_x ? len : wide) / 2, hy = (along_x ? wide : len) / 2, hz = thick / 2;
			s->add_shape(std::make_shared<shape_t>(hop::aa_box<T>(v3<T>(-hx, -hy, -hz), v3<T>(hx, hy, hz))));
			// A solid box's principal inertia, m = 1: (b² + c²)/12 on full lengths.
			s->set_inertia(v3<T>((4 * hy * hy + 4 * hz * hz) / 12, (4 * hx * hx + 4 * hz * hz) / 12,
			                     (4 * hx * hx + 4 * hy * hy) / 12));
			const double across = i * (wide + gap);
			s->set_position(v3<T>(along_x ? 0 : across, along_x ? across : 0, hz + gap + L * (thick + gap)));
			sim.add_solid(s);
			sc.bodies.push_back(s);
		}
	}
	return sc;
}

// Measures shared by headless_scalars, the demos and the web playground, read back in double.

inline constexpr double pi = 3.14159265358979323846; // MSVC has no M_PI

// A body's orientation as a unit double quat.
template <typename S> hop::quat<double> orientation(const S & s) {
	hop::quat<double> q = hop::quat_cast<double>(s.get_orientation_quat());
	hop::normalize(q);
	return q;
}

// Degrees between two unit quats' rotations.
inline double angle_deg(const hop::quat<double> & a, const hop::quat<double> & b) {
	return 2 * std::acos(std::fmin(1.0, std::fabs(hop::dot(a, b)))) * 180 / pi;
}

// The exact orientation of a body that turns at the ω it held over each tick, from the
// identity: step() with the ω read before each update. Against the body's own
// orientation it measures the error of the rotation scalar alone.
struct spin_reference {
	hop::quat<double> q;
	void step(const hop::vec3<double> & w, double dt) {
		const double len = hop::length(w);
		if (len <= 0)
			return;
		hop::quat<double> dq, next;
		hop::set_quat_from_axis_angle(dq, hop::vec3<double>(w.x / len, w.y / len, w.z / len), len * dt);
		hop::mul(next, dq, q);
		q = next;
	}
};

// Kinetic, rotational and gravitational (gravity g along −z) energy of a body; 0 for a
// fixed one. Rotational energy is ½ω_b·I·ω_b with ω_b = Rᵀω in the body frame.
template <typename S> double energy(const S & s, double g) {
	if (s.has_infinite_mass())
		return 0;
	const double m = hop::scalar_cast<double>(s.get_mass());
	const auto v = hop::vec3_cast<double>(s.get_velocity()), w = hop::vec3_cast<double>(s.get_angular_velocity());
	const auto I = hop::vec3_cast<double>(s.get_inertia());
	hop::mat3<double> R;
	hop::set_mat3_from_quat(R, orientation(s));
	hop::vec3<double> wb;
	hop::mul_transposed(wb, R, w);
	return 0.5 * m * hop::dot(v, v) + 0.5 * (I.x * wb.x * wb.x + I.y * wb.y * wb.y + I.z * wb.z * wb.z) +
	       m * g * hop::scalar_cast<double>(s.get_position().z);
}

} // namespace scenes
