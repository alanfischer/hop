// hop::simple_traceable: one simple traceable, a floor, given as is to a hop::lite::simulator
// and through make_traceable to a hop::simulator's shape. Their traces agree, an exact
// trace that leaves the floor isn't blocked, a margin trace meets the inflated floor, and
// a box dropped in the simulator comes to rest on it. In double and in fixed16.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>

#include <hop/fixed16.h>
#include <hop/hop.h>
#include <hop/lite.h>
#include <hop/traceables/simple_traceable_adapter.h>
#include <type_traits>

using namespace hop;

// The ground z <= 0, written against lite's interface only.
template <typename T> struct floor_traceable : simple_traceable<T> {
	void get_bound(aa_box<T> & b) override {
		const T big = scalar_traits<T>::from_int(100);
		b.mins = vec3<T>(-big, -big, -big);
		b.maxs = vec3<T>(big, big, T {});
	}
	void trace_segment(simple_trace_hit<T> & h, const segment<T> & seg) override { sweep(h, seg.origin.z, seg.direction.z); }
	void trace_solid(simple_trace_hit<T> & h, const rounded_box<T> & c, const segment<T> & seg) override {
		sweep(h, seg.origin.z - c.half.z - c.radius, seg.direction.z);
	}
	// The bottom at z moving dz.
	static void sweep(simple_trace_hit<T> & h, T z, T dz) {
		h.user_id = 7;
		h.normal = vec3<T>(T {}, T {}, scalar_traits<T>::one());
		if (z < T {}) {
			h.hit = true;
			h.time = T {};
			h.depth = -z;
		} else if (dz < T {} && z <= -dz) {
			h.hit = true;
			h.time = z / -dz;
		}
	}
};

template <typename T> static double d(T v) { return scalar_traits<T>::to_float(v); }
template <typename T> static T t(double v) { return scalar_traits<T>::from_milli(static_cast<int>(std::lround(v * 1000))); }
template <typename T> static vec3<T> v(double x, double y, double z) { return vec3<T>(t<T>(x), t<T>(y), t<T>(z)); }

template <typename T> static std::shared_ptr<solid<T>> box_solid(const vec3<T> & half) {
	auto s = std::make_shared<solid<T>>();
	aa_box<T> b;
	b.mins = vec3<T>(-half.x, -half.y, -half.z);
	b.maxs = half;
	s->add_shape(std::make_shared<shape<T>>(b));
	return s;
}

template <typename T> static void check(const char * name, double tol) {
	floor_traceable<T> ground;

	lite::simulator<T, 2, 1, true> lw;
	lw.set_traceable(&ground);

	simulator<T> sim;
	{ auto cfg = sim.get_config(); cfg.gravity = v<T>(0, 0, -10); sim.set_config(cfg); }
	auto level = std::make_shared<solid<T>>();
	level->add_shape(std::make_shared<shape<T>>(make_traceable(&ground)));
	level->set_infinite_mass();
	sim.add_solid(level);

	const vec3<T> half = v<T>(0.5, 0.5, 1);
	auto mover = box_solid<T>(half);
	mover->set_infinite_mass();
	mover->set_position(v<T>(0, 0, 3));

	// A box falling 4 from 3 up meets the floor halfway, both ways.
	segment<T> seg;
	seg.origin = v<T>(0, 0, 3);
	seg.direction = v<T>(1, 0, -4);
	lite::trace_hit<T> lh;
	const uint8_t what = lw.trace_solid(lh, rounded_box<T>::box(half), seg);
	collision<T> col;
	sim.trace_solid(col, mover.get(), seg);
	assert(what == decltype(lw)::traceable_hit);
	assert(std::fabs(d(lh.time) - 0.5) < tol && std::fabs(d(col.time) - 0.5) < tol);
	assert(std::fabs(d(col.normal.z) - 1) < tol && col.user_id == 7);
	assert(std::fabs(d(col.point.x) - 0.5) < tol && std::fabs(d(col.point.z) - 1) < tol);
	assert(std::fabs(d(col.impact.z)) < tol); // on the floor, under the box

	// Resting on it and moving up or along: not blocked. Moving into it: blocked at once.
	seg.origin = v<T>(0, 0, 1);
	seg.direction = v<T>(1, 0, 0.5);
	sim.trace_solid(col, mover.get(), seg);
	assert(col.time == scalar_traits<T>::one());
	seg.direction = v<T>(1, 0, 0);
	sim.trace_solid(col, mover.get(), seg);
	assert(col.time == scalar_traits<T>::one());
	seg.direction = v<T>(0, 0, -1);
	sim.trace_solid(col, mover.get(), seg);
	assert(col.time == T {});

	// hop's shapes as rounded boxes: a capsule along an axis fits, a slanted one doesn't.
	rounded_box<T> rb;
	vec3<T> centre;
	assert(to_rounded_box(rb, centre, capsule<T>(v<T>(0, 0, -0.5), v<T>(0, 0, 1), t<T>(0.25))));
	assert(std::fabs(d(centre.z)) < tol && std::fabs(d(rb.half.z) - 0.5) < tol && rb.half.x == T {});
	assert(std::fabs(d(rb.radius) - 0.25) < tol);
	assert(!to_rounded_box(rb, centre, capsule<T>(vec3<T>(), v<T>(0, 1, 1), t<T>(0.25))));

	// A sphere off its solid's centre goes to the traceable as itself, where it sits:
	// the same hit as lite's sphere there.
	auto ball = std::make_shared<solid<T>>();
	ball->add_shape(std::make_shared<shape<T>>(sphere<T>(v<T>(0, 0, 0.25), t<T>(0.5))));
	seg.origin = v<T>(0, 0, 3);
	seg.direction = v<T>(0, 0, -4);
	sim.trace_solid(col, ball.get(), seg);
	segment<T> at = seg;
	at.origin = v<T>(0, 0, 3.25);
	lw.trace_solid(lh, rounded_box<T>::sphere(t<T>(0.5)), at);
	assert(lh.hit && std::fabs(d(col.time) - d(lh.time)) < tol && std::fabs(d(col.time) - 0.6875) < tol);
	assert(std::fabs(d(col.impact.z)) < tol); // the bottom of the ball, on the floor

	// A ray down from 2 meets it at 2.
	seg.origin = v<T>(0, 0, 2);
	seg.direction = v<T>(0, 0, -4);
	sim.trace_segment(col, seg);
	assert(std::fabs(d(col.time) - 0.5) < tol && std::fabs(d(col.point.z)) < tol);

	// A margin trace sees the floor a margin early, as an overlap measured against it.
	collision<T> out[1];
	seg.origin = v<T>(0, 0, 1.1);
	seg.direction = v<T>(0, 0, 0);
	shape<T> floor_shape(make_traceable(&ground));
	const int n = floor_shape.get_traceable()->trace_solid(out, 1, mover.get(), vec3<T>(), mat3<T>(), seg, t<T>(0.25), default_trace_query);
	assert(n == 1 && out[0].time == T {} && std::fabs(d(out[0].depth) - 0.15) < tol);

	// A box dropped on it, in each contact mode, comes to rest on it.
	for (int mode = 0; mode < 2; ++mode) {
		simulator<T> s2;
		auto cfg = s2.get_config();
		cfg.gravity = v<T>(0, 0, -10);
		cfg.default_contact_mode = mode ? contact_mode::speculative : contact_mode::sweep_slide;
		s2.set_config(cfg);
		auto ground_solid = std::make_shared<solid<T>>();
		ground_solid->add_shape(std::make_shared<shape<T>>(make_traceable(&ground)));
		ground_solid->set_infinite_mass();
		ground_solid->set_coefficient_of_gravity(T {}); // infinite mass still falls
		s2.add_solid(ground_solid);
		auto body = box_solid<T>(half);
		body->set_mass(scalar_traits<T>::one());
		body->set_position(v<T>(0, 0, 2));
		s2.add_solid(body);
		double lowest = 10;
		for (int i = 0; i < 240; ++i) {
			s2.update(t<T>(1.0 / 60));
			lowest = std::fmin(lowest, d(body->get_position().z));
		}
		const double z = d(body->get_position().z);
		std::printf("%s %s: rests at %.3f, lowest %.3f\n", name, mode ? "speculative" : "sweep_slide", z, lowest);
		std::fflush(stdout);
		assert(std::fabs(z - 1) < 0.05 && lowest > 0.9);
	}
}

// make_traceable's Q: a simulator<T, Q> with its own rotation scalar takes the same level.
static_assert(std::is_same<decltype(make_traceable<fixed32>(std::declval<simple_traceable<fixed16> *>())),
                           std::unique_ptr<traceable<fixed16, fixed32>>>::value,
              "make_traceable<Q> gives a traceable<T, Q>");

int main() {
	check<double>("double", 1e-6);
	check<fixed16>("fixed16", 1e-3);
	std::printf("test_simple_traceable: ok\n");
	return 0;
}
