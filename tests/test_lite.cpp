// hop::lite: the rounded-box sweep against brute force, the simulator's response,
// springs and ropes, triggers, the traceable and the queries, and the C64 bounce scene in
// double, fixed12 and fixed8.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <hop/hop.h>
#include <hop/lite.h>

#include "../examples/c64/bounce_scene.h"

using namespace hop;
using namespace hop::lite;
using V = vec3<double>;

// Distance from q to the box of half extents h (0 inside it).
static double box_dist(const V & q, const V & h) {
	const double ex = std::fmax(std::fabs(q.x) - h.x, 0), ey = std::fmax(std::fabs(q.y) - h.y, 0), ez = std::fmax(std::fabs(q.z) - h.z, 0);
	return std::sqrt(ex * ex + ey * ey + ez * ez);
}

static double rnd(double lo, double hi) { return lo + (hi - lo) * (std::rand() / (double)RAND_MAX); }

// The exact sweep agrees with a brute-force march: same first-contact time, and a
// normal that points along the distance gradient there.
static void test_sweep_matches_brute_force() {
	std::srand(12345);
	int hits = 0, misses = 0, checked = 0;
	for (int n = 0; n < 20000; ++n) {
		V h(rnd(0, 1), rnd(0, 1), rnd(0, 1));
		double r = rnd(0, 0.6);
		switch (n % 5) {
		case 0: h = V(); break;            // sphere
		case 1: h.x = h.y = 0; break;      // capsule along z
		case 2: r = 0; break;              // box
		case 3: h.z = 0; break;            // flat rounded box
		default: break;
		}
		const V p(rnd(-3, 3), rnd(-3, 3), rnd(-3, 3));
		if (box_dist(p, h) <= r + 1e-6)
			continue; // the inside case has its own test
		const V target(rnd(-1.5, 1.5) * (h.x + r + 0.3), rnd(-1.5, 1.5) * (h.y + r + 0.3), rnd(-1.5, 1.5) * (h.z + r + 0.3));
		V d = target - p;
		if (n % 3 == 0)
			d = d * rnd(0.01, 0.2); // short moves too
		// Brute force: march, then bisect the first crossing.
		const int steps = 4000;
		double t_bf = -1, closest = 1e9;
		for (int k = 1; k <= steps; ++k) {
			const double t = k / (double)steps;
			const double f = box_dist(p + d * t, h) - r;
			closest = std::fmin(closest, f);
			if (f <= 0) {
				double lo = (k - 1) / (double)steps, hi = t;
				for (int b = 0; b < 50; ++b) {
					const double mid = 0.5 * (lo + hi);
					(box_dist(p + d * mid, h) - r <= 0 ? hi : lo) = mid;
				}
				t_bf = hi;
				break;
			}
		}
		const auto hit = sweep_point_rounded_box(p, d, h, r);
		if (t_bf < 0) {
			if (closest < std::sqrt(dot(d, d)) / steps)
				continue; // grazing, finer than the march can see: either answer is fine
			assert(!hit.hit);
			++misses;
		} else {
			assert(hit.hit);
			assert(std::fabs(hit.time - t_bf) * std::sqrt(dot(d, d)) < 1e-3); // within a millimetre of travel
			// Normal: unit, and along the gradient of the distance at the contact.
			const V q = p + d * hit.time;
			const double eps = 1e-6;
			V g((box_dist(q + V(eps, 0, 0), h) - box_dist(q - V(eps, 0, 0), h)) / (2 * eps),
			    (box_dist(q + V(0, eps, 0), h) - box_dist(q - V(0, eps, 0), h)) / (2 * eps),
			    (box_dist(q + V(0, 0, eps), h) - box_dist(q - V(0, 0, eps), h)) / (2 * eps));
			const double gl = std::sqrt(dot(g, g));
			assert(std::fabs(std::sqrt(dot(hit.normal, hit.normal)) - 1) < 1e-6);
			if (gl > 0.5) // undefined exactly on a box edge with r = 0
				assert(dot(hit.normal, g) / gl > 0.999);
			++hits;
		}
		++checked;
	}
	printf("  sweep vs brute force: %d hits, %d misses: OK\n", hits, misses);
	assert(hits > 1000 && misses > 1000);
}

// A move can enter the grown box past one side of a thin core and touch the rounding on
// the other. Fixed cases, since std::rand differs between platforms.
template <typename T> static void test_sweep_across_thin_core(double tol) {
	using tr = scalar_traits<T>;
	const struct {
		int h[3], r, p[3], d[3]; // in thousandths
		double t;
	} cases[] = {
		// Was reported late, inside the shape.
		{ { 858, 45, 71 }, 580, { 1252, -897, 1190 }, { -7, 2265, -1625 }, 0.425331 },
		{ { 34, 536, 286 }, 528, { 411, -2034, -598 }, { -1259, 3416, -456 }, 0.377477 },
		// Was missed altogether.
		{ { 173, 680, 192 }, 593, { -801, -1470, -1675 }, { 204, 466, 2149 }, 0.868564 },
	};
	for (const auto & c : cases) {
		for (int mirror = 0; mirror < 8; ++mirror) {
			const int x = mirror & 1 ? -1 : 1, y = mirror & 2 ? -1 : 1, z = mirror & 4 ? -1 : 1;
			const auto hit = sweep_point_rounded_box(bounce::mv<T>(c.p[0] * x, c.p[1] * y, c.p[2] * z),
			                                         bounce::mv<T>(c.d[0] * x, c.d[1] * y, c.d[2] * z),
			                                         bounce::mv<T>(c.h[0], c.h[1], c.h[2]), tr::from_milli(c.r));
			assert(hit.hit);
			assert(std::fabs(tr::to_float(hit.time) - c.t) < tol);
		}
	}
	printf("  sweep across a thin core: OK\n");
}

static void test_sweep_from_inside() {
	// Inside a box core: out through the nearest face.
	auto hit = sweep_point_rounded_box(V(0.9, 0.2, 0), V(0, 0, 1), V(1, 1, 1), 0.25);
	assert(hit.hit && hit.time == 0);
	assert(hit.normal.x == 1 && hit.normal.y == 0 && hit.normal.z == 0);
	assert(std::fabs(hit.depth - 0.35) < 1e-12);
	// In a rounded corner zone: away from the core corner.
	hit = sweep_point_rounded_box(V(1.1, 1.1, 0), V(), V(1, 1, 1), 0.25);
	assert(hit.hit && hit.time == 0);
	assert(std::fabs(hit.normal.x - std::sqrt(0.5)) < 1e-9 && std::fabs(hit.normal.y - std::sqrt(0.5)) < 1e-9);
	assert(std::fabs(hit.depth - (0.25 - std::sqrt(0.02))) < 1e-9);
	// Touching a face exactly and pressing in is a hit at time 0.
	hit = sweep_point_rounded_box(V(0, 0, 1.25), V(0, 0, -0.1), V(1, 1, 1), 0.25);
	assert(hit.hit && hit.time == 0 && hit.normal.z == 1);
	// Touching and sliding along it is not.
	hit = sweep_point_rounded_box(V(0, 0, 1.25), V(0.1, 0, 0), V(1, 1, 1), 0.25);
	assert(!hit.hit);
	printf("  sweep from inside / touching: OK\n");
}

template <typename T> static double f(T v) { return scalar_traits<T>::to_float(v); }

template <typename T> static lite::simulator<T> floor_simulator() {
	lite::simulator<T> w;
	w.add_static_box(bounce::mv<T>(-3000, -3000, -1000), bounce::mv<T>(3000, 3000, 0));
	return w;
}

// A perfectly elastic sphere dropped from 2 m keeps bouncing to 2 m.
template <typename T> static void test_elastic_drop(const char * name, int dt_milli) {
	using tr = scalar_traits<T>;
	lite::simulator<T> w = floor_simulator<T>();
	const uint8_t b = w.add_body(rounded_box<T>::sphere(tr::half()), bounce::mv<T>(0, 0, 2000), tr::one());
	double prev = 2, lo = 1e9, hi = 0;
	bool rising = false;
	int apexes = 0;
	const int ticks = 8000 / dt_milli;
	for (int t = 0; t < ticks; ++t) {
		w.update(tr::from_milli(dt_milli));
		const double z = f(w.get_position(b).z);
		if (z > prev)
			rising = true;
		else if (rising && z < prev) {
			lo = std::fmin(lo, prev);
			hi = std::fmax(hi, prev);
			++apexes;
			rising = false;
		}
		prev = z;
	}
	printf("    %-7s dt %3d ms: %d apexes in [%.3f, %.3f]\n", name, dt_milli, apexes, lo, hi);
	assert(apexes >= 5);
	// Apexes are sampled at ticks, so up to one tick's travel short of the true top.
	const double slack = 9.81 * (dt_milli / 1000.0) * (dt_milli / 1000.0) + 0.01;
	assert(lo > 2 - slack && hi < 2 + 0.01);
}

// A box set on the floor stays there, without creeping or chattering.
template <typename T> static void test_resting(const char * name) {
	using tr = scalar_traits<T>;
	lite::simulator<T> w = floor_simulator<T>();
	const uint8_t b = w.add_body(rounded_box<T>::box(bounce::mv<T>(500, 500, 500)), bounce::mv<T>(0, 0, 500), tr::one());
	for (int t = 0; t < 600; ++t)
		w.update(tr::from_milli(16));
	const auto p = w.get_position(b);
	assert(std::fabs(f(p.z) - 0.5) < 0.002 && f(p.x) == 0 && f(p.y) == 0);
	assert(std::fabs(f(w.get_velocity(b).z)) < 0.2);
	printf("    %-7s box resting at z = %.4f\n", name, f(p.z));
}

// A mass on a spring oscillates about rest + mg/k. On a rope it falls freely until
// taut, and the rope never stretches.
template <typename T> static void test_links(const char * name) {
	using tr = scalar_traits<T>;
	lite::simulator<T> w;
	const uint8_t a = w.add_body(rounded_box<T>::sphere(tr::from_milli(100)), bounce::mv<T>(0, 0, 4000), tr::one());
	w.add_anchor_spring(a, bounce::mv<T>(0, 0, 6000), tr::one(), tr::from_int(10));
	const uint8_t b = w.add_body(rounded_box<T>::sphere(tr::from_milli(100)), bounce::mv<T>(3000, 0, 5500), tr::one());
	w.add_anchor_rope(b, bounce::mv<T>(3000, 0, 6000), tr::one());
	double sum = 0, lowest_b = 1e9;
	bool rope_free_fall = true;
	const int ticks = 1000;
	for (int t = 0; t < ticks; ++t) {
		w.update(tr::from_milli(16));
		sum += f(w.get_position(a).z);
		lowest_b = std::fmin(lowest_b, f(w.get_position(b).z));
		// Until the rope is taut (1 m below the anchor), b falls like a stone.
		// (Leapfrog is exact under constant gravity; the step is 16 ms as T holds it.)
		const double tt = (t + 1) * f(tr::from_milli(16)), free = 5.5 - 0.5 * 9.81 * tt * tt;
		if (free > 5.0 && std::fabs(f(w.get_position(b).z) - free) > 0.01)
			rope_free_fall = false;
	}
	const double mean = sum / ticks, want = 6 - (1 + 9.81 / 10);
	printf("    %-7s spring mean z %.3f (equilibrium %.3f), rope free fall %s, lowest %.3f\n", name, mean, want, rope_free_fall ? "yes" : "no", lowest_b);
	assert(std::fabs(mean - want) < 0.05);
	assert(rope_free_fall);
	// Caught at the rope's length, 1 m below the anchor, and never further.
	assert(std::fabs(lowest_b - 5.0) < 0.005);
}

// A trigger reports overlaps and blocks nothing.
template <typename T> static void test_trigger(const char * name) {
	using tr = scalar_traits<T>;
	lite::simulator<T> w = floor_simulator<T>();
	const uint8_t pad = w.add_body(rounded_box<T>::box(bounce::mv<T>(1000, 1000, 100)), bounce::mv<T>(0, 0, 100), T {}, body_static | body_trigger);
	const uint8_t b = w.add_body(rounded_box<T>::sphere(tr::from_milli(300)), bounce::mv<T>(0, 0, 1000), tr::one());
	w.set_restitution(b, T {}); // lands and stays
	assert(!w.overlaps(pad, b));
	bool touched = false;
	double lowest = 1e9;
	for (int t = 0; t < 100; ++t) {
		w.update(tr::from_milli(16));
		touched |= w.overlaps(pad, b);
		lowest = std::fmin(lowest, f(w.get_position(b).z));
	}
	assert(touched);
	assert(lowest < 0.31); // fell through the pad (top at 0.2) to the floor
	printf("    %-7s trigger: OK\n", name);
}

// A body that touches a trigger only mid-tick still touched it: an elastic ball
// bouncing on the floor through a thin pad at long ticks is often above the pad at both
// ends of the tick it bounced in. Every tick with a bounce on the floor must report the
// pad touched, and some of them must be ticks whose end alone doesn't overlap it.
template <typename T> static void test_trigger_mid_tick(const char * name) {
	using tr = scalar_traits<T>;
	lite::simulator<T> w = floor_simulator<T>();
	const uint8_t pad = w.add_body(rounded_box<T>::box(bounce::mv<T>(1000, 1000, 100)), bounce::mv<T>(0, 0, 100), T {}, body_static | body_trigger);
	const uint8_t b = w.add_body(rounded_box<T>::sphere(tr::from_milli(300)), bounce::mv<T>(0, 0, 1500), tr::one());
	static bool hit_floor;
	using body = typename lite::simulator<T>::solid_ptr;
	w.set_hit_callback([](void *, const body &, const body &, T, const vec3<T> &) { hit_floor = true; }, nullptr);
	int bounces = 0, mid_tick_only = 0;
	for (int t = 0; t < 400; ++t) {
		hit_floor = false;
		w.update(tr::from_milli(150));
		const bool touched = w.touched(pad, b), at_end = w.overlaps(pad, b);
		assert(touched || !at_end); // the tick's end is one of the moments tested
		if (hit_floor) {
			++bounces;
			assert(touched);
			mid_tick_only += !at_end;
		}
	}
	assert(bounces > 50 && mid_tick_only > 0);
	printf("    %-7s trigger touched mid-tick: OK (%d bounces, %d seen only mid-tick)\n", name, bounces, mid_tick_only);
}

// The C64 scene: nothing leaves the room, nothing sticks, energy never grows.
template <typename T> static void test_bounce_scene(const char * name, int dt_milli, int seconds) {
	using tr = scalar_traits<T>;
	bounce::scene<T> s;
	bounce::build(s);
	auto & w = s.sim;
	const uint8_t dyn[] = { s.box, s.pendulum, s.leash, s.octa, s.partner, s.bola_a, s.bola_b };
	auto energy = [&] {
		double e = 0;
		for (uint8_t i : dyn) {
			const auto v = w.get_velocity(i);
			e += 0.5 * (f(v.x) * f(v.x) + f(v.y) * f(v.y) + f(v.z) * f(v.z)) + 9.81 * f(w.get_position(i).z);
		}
		for (int l = 0; l < w.link_count(); ++l) {
			const auto a = w.get_position(w.link_body_a(l)), b = w.link_end(l);
			const double dx = f(b.x) - f(a.x), dy = f(b.y) - f(a.y), dz = f(b.z) - f(a.z);
			const double len = std::sqrt(dx * dx + dy * dy + dz * dz), rest = f(w.link_rest_length(l));
			if (w.get_link_type(l) == link_type::spring) // a rope stores nothing
				e += 0.5 * f(w.link_stiffness(l)) * (len - rest) * (len - rest);
		}
		return e;
	};
	// Settle the leash out of the wall it starts in (as the full demo's does).
	w.update(tr::from_milli(dt_milli));
	const double e0 = energy();
	double e_max = e0, e_min = e0;
	int escapes = 0, stuck = 0, pad_ticks = 0;
	const int ticks = seconds * 1000 / dt_milli;
	vec3<T> prev[7];
	for (int k = 0; k < 7; ++k)
		prev[k] = w.get_position(dyn[k]);
	for (int t = 0; t < ticks; ++t) {
		w.update(tr::from_milli(dt_milli));
		for (int k = 0; k < 7; ++k) {
			const uint8_t i = dyn[k];
			const auto p = w.get_position(i), v = w.get_velocity(i);
			const auto c = w.get_shape(i);
			const double tol = 0.02;
			if (std::fabs(f(p.x)) + f(c.half.x) + f(c.radius) > 3 + tol || std::fabs(f(p.y)) + f(c.half.y) + f(c.radius) > 3 + tol ||
			    f(p.z) - f(c.half.z) - f(c.radius) < -tol || f(p.z) + f(c.half.z) + f(c.radius) > 6 + tol)
				++escapes;
			const double speed = std::sqrt(f(v.x) * f(v.x) + f(v.y) * f(v.y) + f(v.z) * f(v.z));
			// Stuck: moving but not moving. A body at rest carries the leapfrog's half tick
			// of gravity in its velocity (0.74 m/s at 150 ms), so only faster than that.
			if (speed > 0.5 + 9.81 * dt_milli / 2000.0 && p == prev[k])
				++stuck;
			prev[k] = p;
			pad_ticks += w.overlaps(s.pad, i);
		}
		const double e = energy();
		e_max = std::fmax(e_max, e);
		e_min = std::fmin(e_min, e);
	}
	printf("    %-7s dt %3d ms, %d s: energy %.1f -> %.1f [%.1f, %.1f], escapes %d, stuck %d, pad body-ticks %d\n", name, dt_milli, seconds, e0,
	       energy(), e_min, e_max, escapes, stuck, pad_ticks);
	assert(escapes == 0);
	assert(stuck <= 7 * ticks / 100); // under 1% of body-ticks
	assert(e_max < e0 * 1.1);
	assert(e_min > e0 * 0.2);
	assert(pad_ticks > 0);
}

// The renderer's sizes for the C64 scene (bounce_scene.h) are the shared room's bodies'.
template <typename T> static void test_bounce_sizes() {
	bounce::scene<T> s;
	bounce::build(s);
	auto check = [&](uint8_t i, const bounce::size_mm & z) {
		const auto c = s.sim.get_shape(i);
		assert(c.half == bounce::mv<T>(z.hx, z.hy, z.hz) && c.radius == bounce::m<T>(z.r));
	};
	check(s.box, bounce::box_size);
	check(s.pendulum, bounce::pendulum_size);
	check(s.leash, bounce::leash_size);
	check(s.octa, bounce::octa_size);
	check(s.partner, bounce::partner_size);
	check(s.bola_a, bounce::bola_size);
	check(s.bola_b, bounce::bola_size);
	check(s.pad, bounce::pad_size);
	assert(s.sim.get_position(s.pad) == bounce::mv<T>(bounce::pad_x, bounce::pad_y, bounce::pad_z));
}

// Links removed, their indices used again, and a link's fixed point moved.
template <typename T> static void test_remove_links() {
	using tr = scalar_traits<T>;
	auto v = [](int x, int y, int z) { return bounce::mv<T>(x, y, z); };
	lite::simulator<T, 4, 3> w;
	auto config = w.get_config();
	config.gravity = vec3<T>();
	w.set_config(config);
	const auto a = w.add_body(rounded_box<T>::sphere(tr::from_milli(250)), v(0, 0, 0), tr::one());
	const auto b = w.add_body(rounded_box<T>::sphere(tr::from_milli(250)), v(3000, 0, 0), tr::one());
	const T k = tr::from_int(20), c = tr::from_int(4);
	const auto l0 = w.add_anchor_spring(a, v(0, 0, 0), T {}, k, c);
	const auto l1 = w.add_anchor_spring(b, v(3000, 0, 0), T {}, k, c);
	const auto l2 = w.add_rope(a, b, tr::from_int(4), k, c); // a stiffness, ignored
	assert(l0 == 0 && l1 == 1 && l2 == 2 && !w.add_rope(a, b, tr::from_int(4)));
	// Moved, the spring's fixed point takes the body with it.
	l0->set_end_point(v(0, 2000, 0));
	for (int i = 0; i < 320; ++i)
		w.update(tr::from_milli(16));
	assert(std::fabs(f(a->get_position().y) - 2) < 0.05 && std::fabs(f(b->get_position().x) - 3) < 0.05);
	// Without it the body stays put; the others keep their indices, and the next link takes its.
	w.remove_constraint(l0);
	assert(w.link_count() == 3 && w.get_link_type(0) == link_type::none && w.get_link_type(1) == link_type::spring);
	a->set_velocity(vec3<T>());
	w.update(tr::from_milli(16));
	const auto at = a->get_position();
	w.update(tr::from_milli(16));
	assert(a->get_position() == at);
	assert(w.add_anchor_rope(a, v(0, 0, 0), tr::one()) == 0 && w.link_count() == 3);
	w.remove_constraint(uint8_t(1));
	w.remove_constraint(uint8_t(2));
	assert(w.link_count() == 1);
	// A link between bodies, given a fixed point, lets go of its second body.
	const auto l = w.add_spring(a, b, T {}, k, c);
	l->set_end_point(v(0, 0, 1000));
	assert(!l->get_end_solid() && l->get_end_point() == v(0, 0, 1000));
}

// Asleep, a body stays put, without gravity, until it is woken: by hand, or by a hit.
template <typename T> static void test_sleep() {
	using tr = scalar_traits<T>;
	lite::simulator<T, 4, 1> w;
	const auto a = w.add_body(rounded_box<T>::sphere(tr::half()), bounce::mv<T>(0, 0, 0), tr::from_int(2));
	const auto b = w.add_body(rounded_box<T>::sphere(tr::half()), bounce::mv<T>(0, 0, 3000), tr::one());
	assert(a->active() && !a->has_infinite_mass() && a->get_mass() == tr::from_int(2));
	w.update(tr::from_milli(16)); // accelerations worked out with it awake
	a->deactivate();
	const auto at = a->get_position();
	bool hit = false;
	int ticks = 0;
	for (; ticks < 100 && !hit; ++ticks) {
		w.update(tr::from_milli(16));
		hit = b->get_velocity().z > a->get_velocity().z; // parting: they have met
		assert(a->get_position() == at);
		assert(!a->active());
	}
	assert(hit && ticks > 20);
	w.update(tr::from_milli(16));
	assert(a->active() && a->get_position().z < at.z && a->get_velocity().z < -tr::one());
	assert(f(b->get_position().z) - f(a->get_position().z) > 0.99); // and never let it through

	a->deactivate();
	assert(a->get_velocity() == vec3<T>());
	const auto there = a->get_position();
	a->activate();
	for (int i = 0; i < 4; ++i) // enough for a fixed8 to show it
		w.update(tr::from_milli(16));
	assert(a->active() && a->get_position().z < there.z);
	a->deactivate();
	a->set_velocity(bounce::mv<T>(1000, 0, 0));
	assert(a->active() && a->get_velocity().x == tr::one());
}

// Past 64 bodies the triggers' sets are words, and past 128 broadphase's count needs more
// than a byte: a body that sweeps through 200 others at once meets every one's bounds.
template <typename T> static void test_many_bodies() {
	using tr = scalar_traits<T>;
	lite::simulator<T, 250, 1> w;
	auto config = w.get_config();
	config.gravity = vec3<T>();
	w.set_config(config);
	const auto mover = w.add_body(rounded_box<T>::sphere(tr::half()), bounce::mv<T>(0, 0, 5000), tr::one());
	uint8_t pads[2];
	pads[0] = w.add_body(rounded_box<T>::sphere(tr::half()), bounce::mv<T>(0, 0, 5000), T {}, lite::body_trigger);
	for (int i = 0; i < 200; ++i)
		assert(w.add_body(rounded_box<T>::box(bounce::mv<T>(2000, 2000, 100)), bounce::mv<T>(0, 0, 0), T {}));
	pads[1] = w.add_body(rounded_box<T>::sphere(tr::one()), bounce::mv<T>(0, 0, 1000), T {}, lite::body_trigger);
	assert(pads[1] == 202);
	w.update(tr::from_milli(16));
	assert(w.touched(pads[0], mover) && !w.touched(pads[1], mover));
	mover->set_velocity(bounce::mv<T>(0, 0, -100000)); // 10 m in one 100 ms tick
	w.update(tr::from_milli(100));
	assert(mover->get_position().z > tr::half()); // stopped by them
	assert(w.touched(pads[1], mover));
}

// Without rotation or friction, hop's calls for them do nothing.
static void test_ignored_calls() {
	using T = double;
	lite::simulator<T, 4, 1> w;
	static_assert(!decltype(w)::has_rotation && !decltype(w)::has_friction);
	static_assert(hop::simulator<T>::has_rotation && hop::simulator<T>::has_friction);
	const auto b = w.add_body(rounded_box<T>::sphere(1), vec3<T>(1, 2, 3), 1);
	b->set_inertia(vec3<T>(1, 1, 1));
	b->set_angular_velocity(vec3<T>(1, 0, 0));
	b->set_orientation_from_quat(quat<T>(1, 0, 0, 0));
	w.update(0.01);
	assert(b->get_angular_velocity() == vec3<T>() && b->get_orientation_quat() == quat<T>());
	// A convex solid is the sphere that reaches its corners: a cube of half extent 1.
	convex_solid<T> cube;
	for (int s = -1; s <= 1; s += 2) {
		cube.planes.push_back({ { T(s), 0, 0 }, 1 });
		cube.planes.push_back({ { 0, T(s), 0 }, 1 });
		cube.planes.push_back({ { 0, 0, T(s) }, 1 });
	}
	const auto c = w.add_body(cube, vec3<T>(9, 0, 0), 1)->get_rounded_box();
	assert(c.half == vec3<T>() && std::fabs(c.radius - std::sqrt(3.0)) < 1e-12);
}

template <typename T> using traced_simulator = lite::simulator<T, 16, 8, true>;

// A traceable that is one box: the static box floor_simulator adds, as static geometry.
template <typename T> struct box_traceable : lite::traceable<T> {
	vec3<T> center, half;
	int traces = 0;
	box_traceable(const vec3<T> & mins, const vec3<T> & maxs) {
		const T two = scalar_traits<T>::from_int(2);
		center = vec3<T>((mins.x + maxs.x) / two, (mins.y + maxs.y) / two, (mins.z + maxs.z) / two);
		half = vec3<T>((maxs.x - mins.x) / two, (maxs.y - mins.y) / two, (maxs.z - mins.z) / two);
	}
	void get_bound(aa_box<T> & b) override {
		b.mins = vec3<T>(center.x - half.x, center.y - half.y, center.z - half.z);
		b.maxs = vec3<T>(center.x + half.x, center.y + half.y, center.z + half.z);
	}
	void trace_segment(trace_hit<T> & r, const segment<T> & s) override { trace_solid(r, rounded_box<T> {}, s); }
	void trace_solid(trace_hit<T> & r, const rounded_box<T> & c, const segment<T> & s) override {
		const vec3<T> p(s.origin.x - center.x, s.origin.y - center.y, s.origin.z - center.z);
		const vec3<T> h(half.x + c.half.x, half.y + c.half.y, half.z + c.half.z);
		static_cast<sweep_hit<T> &>(r) = sweep_point_rounded_box(p, s.direction, h, c.radius);
		r.user_id = 7;
		++traces;
	}
};

template <typename T> struct hit_log {
	int on_traceable = 0, on_bodies = 0;
	template <typename Body> static void cb(void * user, const Body &, const Body & b, T, const vec3<T> &) {
		hit_log * log = static_cast<hit_log *>(user);
		(b == lite::simulator<T>::traceable_hit ? log->on_traceable : log->on_bodies)++;
	}
};

// A floor as a traceable behaves exactly as the same floor as a static body: bodies
// dropped on it, bouncing off it and each other, move bit for bit alike.
template <typename T> static void test_traceable_floor(const char * name, int dt_milli) {
	using tr = scalar_traits<T>;
	lite::simulator<T> a = floor_simulator<T>();
	traced_simulator<T> b;
	box_traceable<T> floor(bounce::mv<T>(-3000, -3000, -1000), bounce::mv<T>(3000, 3000, 0));
	b.set_traceable(&floor);
	hit_log<T> log_a, log_b;
	a.set_hit_callback(&hit_log<T>::cb, &log_a);
	b.set_hit_callback(&hit_log<T>::cb, &log_b);
	auto add = [](auto * w) {
		const uint8_t s = w->add_body(rounded_box<T>::sphere(tr::from_milli(300)), bounce::mv<T>(0, 0, 2000), tr::one());
		w->set_velocity(s, bounce::mv<T>(400, 0, 0));
		w->set_restitution(s, tr::from_milli(700));
		const uint8_t c =
		    w->add_body(rounded_box<T>::box(bounce::mv<T>(250, 250, 250)), bounce::mv<T>(1200, 100, 1000), tr::one());
		w->set_restitution(c, tr::from_milli(500));
		w->add_body(
		    rounded_box<T>::capsule(2, tr::from_milli(200), tr::from_milli(200)), bounce::mv<T>(-800, 0, 3000), tr::one());
	};
	add(&a);
	add(&b);
	// The floor is body 0 of a: b's bodies are one index lower.
	for (int t = 0; t < 4000 / dt_milli; ++t) {
		a.update(tr::from_milli(dt_milli));
		b.update(tr::from_milli(dt_milli));
		for (uint8_t k = 0; k < 3; ++k) {
			const auto pa = a.get_position(k + 1), pb = b.get_position(k);
			const auto va = a.get_velocity(k + 1), vb = b.get_velocity(k);
			assert(pa.x == pb.x && pa.y == pb.y && pa.z == pb.z);
			assert(va.x == vb.x && va.y == vb.y && va.z == vb.z);
		}
	}
	assert(log_b.on_traceable > 0 && floor.traces > 0);
	assert(log_a.on_bodies == log_b.on_traceable + log_b.on_bodies);
	printf("    %-7s dt %3d ms: same as a static floor; %d bounces on it, %d between bodies, %d traces\n",
	       name,
	       dt_milli,
	       log_b.on_traceable,
	       log_b.on_bodies,
	       floor.traces);
}

// A wall at a slant, x·0.6 + y·0.8 ≤ 0, as a traceable: a sphere's sweep against the plane.
template <typename T> struct slant_traceable : lite::traceable<T> {
	vec3<T> n { scalar_traits<T>::from_milli(600), scalar_traits<T>::from_milli(800), T {} };
	void get_bound(aa_box<T> & b) override {
		const T big = scalar_traits<T>::from_int(20);
		b.mins = vec3<T>(-big, -big, -big);
		b.maxs = vec3<T>(big, big, big);
	}
	void trace_segment(trace_hit<T> & r, const segment<T> & s) override { trace_solid(r, rounded_box<T> {}, s); }
	void trace_solid(trace_hit<T> & r, const rounded_box<T> & c, const segment<T> & s) override {
		r = trace_hit<T> {};
		const T dist = s.origin.x * n.x + s.origin.y * n.y + s.origin.z * n.z - c.radius;
		const T dn = s.direction.x * n.x + s.direction.y * n.y + s.direction.z * n.z;
		if (dist <= T {}) { // touching, or in
			r.hit = true;
			r.normal = n;
			r.depth = -dist;
		} else if (dn < T {} && dist + dn < T {}) {
			r.hit = true;
			r.time = dist / -dn;
			r.normal = n;
		}
	}
};

// A ball held against a slanted wall slides down it, whatever its speed along it. Once a
// bounce leaves its velocity along the wall, the move can round to into the wall where the
// velocity itself is along it: the sweep and the bounce must reckon leaving alike, or each
// leaves the ball to the other and it hangs on the wall.
template <typename T> static void test_traceable_slant(const char * name) {
	using tr = scalar_traits<T>;
	int stuck = 0;
	for (int k = 1; k <= 40; ++k) {
		traced_simulator<T> w;
		slant_traceable<T> wall;
		w.set_traceable(&wall);
		const T r = tr::from_milli(250);
		const uint8_t b =
		    w.add_body(rounded_box<T>::sphere(r), vec3<T>(wall.n.x * r, wall.n.y * r, tr::from_int(5)), tr::one());
		w.set_restitution(b, T {});
		// Into the wall a little, and along it k·0.13 m/s.
		const T along = tr::from_milli(130 * k);
		w.set_velocity(b,
		               vec3<T>(-tr::from_milli(100) + tr::from_milli(800) * along, -tr::from_milli(600) * along, T {}));
		for (int t = 0; t < 20; ++t)
			w.update(tr::from_milli(50));
		if (f(w.get_position(b).z) > 5 - 2) // a second's fall is 4.9 m
			++stuck;
	}
	assert(stuck == 0);
	printf("    %-7s a ball slides down a slanted wall at 40 speeds along it\n", name);
}

// The queries: what a shape or a point meets, the nearest first, leaving out triggers
// and the body asked to be ignored, and the traceable where nothing is nearer.
template <typename T> static void test_queries(const char * name) {
	using tr = scalar_traits<T>;
	traced_simulator<T> w;
	box_traceable<T> floor(bounce::mv<T>(-3000, -3000, -1000), bounce::mv<T>(3000, 3000, 0));
	w.set_traceable(&floor);
	const uint8_t box = w.add_body(rounded_box<T>::box(bounce::mv<T>(500, 500, 500)), bounce::mv<T>(0, 0, 1000), T {});
	w.add_body(rounded_box<T>::box(bounce::mv<T>(500, 500, 100)), bounce::mv<T>(0, 0, 2500), T {}, body_trigger);
	segment<T> down;
	down.origin = bounce::mv<T>(0, 0, 3000);
	down.direction = bounce::mv<T>(0, 0, -3000);
	const rounded_box<T> ball = rounded_box<T>::sphere(tr::from_milli(250));
	trace_hit<T> hit;
	// A ball falling onto the box, through the trigger: stops 0.25 above the box's top.
	assert(w.trace_solid(hit, ball, down) == box);
	assert(std::fabs(f(hit.time) * 3 - (3 - 1.75)) < 0.01 && f(hit.normal.z) > 0.99 && hit.user_id == 0);
	// Ignoring the box: the floor, the traceable, under it.
	assert(w.trace_solid(hit, ball, down, box) == (lite::simulator<T>::traceable_hit));
	assert(std::fabs(f(hit.time) * 3 - (3 - 0.25)) < 0.01 && hit.user_id == 7);
	// A point beside the box, straight down: the floor.
	segment<T> ray = down;
	ray.origin.x = bounce::m<T>(1000);
	assert(w.trace_segment(hit, ray) == (lite::simulator<T>::traceable_hit));
	assert(std::fabs(f(hit.time) - 1) < 0.01 && hit.user_id == 7);
	// Up from the floor's surface, leaving it: nothing.
	segment<T> up;
	up.origin = bounce::mv<T>(1000, 0, 250);
	up.direction = bounce::mv<T>(0, 0, 1000);
	assert(w.trace_solid(hit, ball, up) == (lite::simulator<T>::none));
	// With no traceable, the floor is gone.
	w.set_traceable(nullptr);
	assert(w.trace_solid(hit, ball, down, box) == (lite::simulator<T>::none));
	printf("    %-7s queries: bodies, triggers left out, ignore, the traceable\n", name);
}

// A static body the game moves itself, as a player or a lift: lite never moves it, but its
// velocity is what a bounce off it sees, and a body may not follow it in as it would one
// that moves later in the tick.
template <typename T> static void test_kinematic(const char * name) {
	using tr = scalar_traits<T>;
	const T dt = tr::from_milli(50);
	const T half = tr::from_milli(500);
	{ // Touching, and moving away faster than the ball follows: the ball never enters it. (The
	  // box first: on the first tick, a body that moved later would be the box.)
		lite::simulator<T> w;
		const uint8_t box =
		    w.add_body(rounded_box<T>::box(vec3<T>(half, half, half)), vec3<T>(tr::from_milli(750), T {}, T {}), T {});
		const uint8_t ball =
		    w.add_body(rounded_box<T>::sphere(tr::from_milli(250)), vec3<T>(), tr::one(), body_no_gravity);
		w.set_velocity(ball, vec3<T>(tr::one(), T {}, T {}));
		w.set_velocity(box, vec3<T>(tr::from_int(2), T {}, T {}));
		for (int t = 0; t < 20; ++t) {
			w.update(dt);
			assert(f(w.get_position(box).x) - f(w.get_position(ball).x) >= 0.75 - 1e-3);
			const vec3<T> p = w.get_position(box);
			w.set_position(box, vec3<T>(p.x + tr::from_int(2) * dt, p.y, p.z));
		}
	}
	{ // Coming at the ball: an elastic bounce off it, at their closing speed.
		lite::simulator<T> w;
		const uint8_t ball =
		    w.add_body(rounded_box<T>::sphere(tr::from_milli(250)), vec3<T>(), tr::one(), body_no_gravity);
		const uint8_t box =
		    w.add_body(rounded_box<T>::box(vec3<T>(half, half, half)), vec3<T>(tr::from_milli(770), T {}, T {}), T {});
		w.set_velocity(ball, vec3<T>(tr::one(), T {}, T {}));
		w.set_velocity(box, vec3<T>(-tr::one(), T {}, T {}));
		w.update(dt);
		assert(std::fabs(f(w.get_velocity(ball).x) + 3) < 0.01); // 2·(−1) − 1
	}
	printf("    %-7s a static body the game moves: its velocity bounces, no following it in\n", name);
}

int main() {
	test_bounce_sizes<double>();
	test_bounce_sizes<fixed12>();
	test_bounce_sizes<fixed8>();
	test_remove_links<double>();
	test_remove_links<fixed16>();
	test_remove_links<fixed8>();
	test_sleep<double>();
	test_sleep<fixed16>();
	test_sleep<fixed8>();
	test_many_bodies<double>();
	test_many_bodies<fixed16>();
	test_many_bodies<fixed8>();
	test_ignored_calls();
	printf("test_lite:\n");
	test_sweep_matches_brute_force();
	test_sweep_across_thin_core<double>(1e-4);
	test_sweep_across_thin_core<fixed16>(2e-3);
	test_sweep_across_thin_core<fixed12>(2e-2);
	test_sweep_from_inside();
	printf("  elastic drop:\n");
	test_elastic_drop<double>("double", 16);
	test_elastic_drop<double>("double", 100);
	test_elastic_drop<fixed12>("fixed12", 16);
	test_elastic_drop<fixed12>("fixed12", 100);
	test_elastic_drop<fixed16>("fixed16", 16);
	test_elastic_drop<fixed8>("fixed8", 16);
	test_elastic_drop<fixed8>("fixed8", 100);
	printf("  resting:\n");
	test_resting<double>("double");
	test_resting<fixed12>("fixed12");
	test_resting<fixed8>("fixed8");
	printf("  links:\n");
	test_links<double>("double");
	test_links<fixed12>("fixed12");
	test_links<fixed8>("fixed8");
	printf("  triggers:\n");
	test_trigger<double>("double");
	test_trigger<fixed12>("fixed12");
	test_trigger<fixed8>("fixed8");
	test_trigger_mid_tick<double>("double");
	test_trigger_mid_tick<fixed12>("fixed12");
	test_trigger_mid_tick<fixed8>("fixed8");
	printf("  traceable:\n");
	test_traceable_floor<double>("double", 16);
	test_traceable_floor<double>("double", 100);
	test_traceable_floor<fixed12>("fixed12", 16);
	test_traceable_floor<fixed12>("fixed12", 100);
	test_traceable_floor<fixed16>("fixed16", 50);
	test_traceable_floor<fixed8>("fixed8", 150);
	test_traceable_slant<double>("double");
	test_traceable_slant<fixed12>("fixed12");
	test_traceable_slant<fixed16>("fixed16");
	test_queries<double>("double");
	test_queries<fixed12>("fixed12");
	test_queries<fixed16>("fixed16");
	printf("  kinematic:\n");
	test_kinematic<double>("double");
	test_kinematic<fixed12>("fixed12");
	test_kinematic<fixed16>("fixed16");
	printf("  bounce scene:\n");
	test_bounce_scene<double>("double", 16, 60);
	test_bounce_scene<double>("double", 100, 60);
	test_bounce_scene<fixed12>("fixed12", 16, 60);
	test_bounce_scene<fixed12>("fixed12", 100, 60);
	// The C64 runs it at 200 ms: hop's swept collision takes big steps.
	test_bounce_scene<double>("double", 200, 60);
	test_bounce_scene<fixed12>("fixed12", 200, 60);
	// fixed8: the C64 runs it at 150 ms; at 200 ms it grows unstable after minutes.
	test_bounce_scene<fixed8>("fixed8", 16, 60);
	test_bounce_scene<fixed8>("fixed8", 100, 60);
	test_bounce_scene<fixed8>("fixed8", 150, 600);
	printf("All lite tests passed.\n");
	return 0;
}
