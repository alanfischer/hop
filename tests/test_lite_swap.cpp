// One game, two engines: code written against hop::lite::simulator's add_body, its solids, its
// links, its settings (get_config and set_config), its level and its traces builds unchanged
// against a hop::simulator, and the scene comes out the same in both.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <hop/lite.h>
#include <hop/traceables/simple_traceable.h>
#include <type_traits>
#include <vector>

using namespace hop;
using V = vec3<double>;
using RB = rounded_box<double>;

static int failures = 0;
#define CHECK(c)                                                       \
	do {                                                               \
		if (!(c)) {                                                    \
			std::printf("FAILED %s:%d: %s\n", __FILE__, __LINE__, #c); \
			++failures;                                                \
		}                                                              \
	} while (0)

// The game: only what the two share. Simulator is a lite::simulator or a hop::simulator.
template <typename Simulator> struct game {
	typename Simulator::solid_ptr floor, ball, crate, pill, ghost;

	void setup(Simulator & w) {
		floor = w.add_static_box(V(-20, -20, -1), V(20, 20, 0));
		ball = w.add_body(RB::sphere(0.5), V(0, 0, 3), 1);
		crate = w.add_body(RB::box(V(0.5, 0.5, 0.5)), V(4, 0, 2), 2);
		pill = w.add_body(RB::capsule(2, 0.5, 0.25), V(-4, 0, 2), 1, body_no_gravity);
		ghost = w.add_body(RB::sphere(1), V(0, 0, 0.5), 0, body_trigger);
		ball->set_restitution(0.5);
		crate->set_restitution(0);
		pill->set_velocity(V(1, 0, 0));
	}
	void run(Simulator & w, double seconds) {
		for (int i = 0; i < int(seconds / 0.05 + 0.5); ++i)
			w.update(0.05);
	}
};

template <typename Simulator> static void check_scene(Simulator & w, const char * name) {
	game<Simulator> g;
	g.setup(w);
	// Every body exists, the floor too: in lite it is index 0, which must still be a body.
	CHECK(g.floor && g.ball && g.crate && g.pill && g.ghost);
	CHECK(!!g.floor);
	g.run(w, 5);
	const V b = g.ball->get_position(), c = g.crate->get_position(), p = g.pill->get_position();
	std::printf("  %-9s ball (%.3f %.3f %.3f)  crate (%.3f %.3f %.3f)  pill (%.3f %.3f %.3f)\n", name, b.x, b.y, b.z, c.x, c.y, c.z, p.x,
	            p.y, p.z);
	// The ball fell through the trigger and settled on the floor; so did the crate. The pill,
	// without gravity, coasted 5 m.
	CHECK(std::fabs(b.z - 0.5) < 0.02 && std::fabs(b.x) < 1e-6);
	CHECK(std::fabs(c.z - 0.5) < 0.02);
	CHECK(std::fabs(p.x - 1) < 0.01 && std::fabs(p.z - 2) < 1e-6);
	CHECK(std::fabs(g.ghost->get_position().z - 0.5) < 1e-9); // a trigger doesn't move
	// The shapes read back as made.
	const RB pr = g.pill->get_rounded_box();
	CHECK(pr.half.x == 0 && pr.half.y == 0 && std::fabs(pr.half.z - 0.5) < 1e-12 && std::fabs(pr.radius - 0.25) < 1e-12);
	const RB fr = g.floor->get_rounded_box();
	CHECK(std::fabs(fr.half.x - 20) < 1e-12 && std::fabs(fr.half.z - 0.5) < 1e-12 && fr.radius == 0);
}

// Links and gravity: the same calls, and the same rest positions (a rope a little longer in
// hop, whose rope is a stiff spring and lite's a hard limit).
template <typename Simulator> static void check_links(Simulator & w, const char * name) {
	const auto bob = w.add_body(RB::sphere(0.25), V(0, 0, 8), 1);
	const auto top = w.add_body(RB::sphere(0.25), V(5, 0, 8), 1);
	const auto low = w.add_body(RB::sphere(0.25), V(5, 0, 6), 1);
	const auto spring = w.add_anchor_spring(bob, V(0, 0, 10), 1, 50, 4);
	const auto rope = w.add_anchor_rope(top, V(5, 0, 10), 2);
	const auto tie = w.add_rope(top, low, 2);
	CHECK(spring && rope && tie);
	CHECK(spring->get_type() == Simulator::constraint_type::spring && rope->get_type() == Simulator::constraint_type::rope);
	CHECK(spring->get_start_solid()->get_position().x == 0 && !spring->get_end_solid());
	CHECK(spring->get_end_point().z == 10 && tie->get_end_solid()->get_position().z == 6);
	CHECK(spring->get_rest_length() == 1 && spring->get_spring_constant() == 50 && spring->get_damping_constant() == 4);
	CHECK(rope->get_rest_length() == 2);

	auto run = [&](double seconds) {
		for (int i = 0; i < int(seconds * 60 + 0.5); ++i)
			w.update(1.0 / 60);
	};
	run(10);
	const double b1 = bob->get_position().z, t1 = top->get_position().z, l1 = low->get_position().z;
	auto config = w.get_config();
	config.gravity = V(0, 0, -4.905); // half
	w.set_config(config);
	CHECK(w.get_config().gravity.z == -4.905);
	run(10);
	const double b2 = bob->get_position().z, t2 = top->get_position().z, l2 = low->get_position().z;
	std::printf("  %-9s spring bob %.3f -> %.3f   rope top %.3f -> %.3f, low %.3f -> %.3f\n", name, b1, b2, t1, t2, l1, l2);
	// The spring hangs its rest length and mg/k below the anchor, at either gravity.
	CHECK(std::fabs(b1 - (9 - 9.81 / 50)) < 0.01);
	CHECK(std::fabs(b2 - (9 - 4.905 / 50)) < 0.01);
	// The ropes hang their lengths below, give or take hop's stretch.
	CHECK(std::fabs(t1 - 8) < 0.06 && std::fabs(l1 - 6) < 0.12);
	CHECK(std::fabs(t2 - 8) < 0.06 && std::fabs(l2 - 6) < 0.12);
}

// Links moved and taken away, and a body put to sleep; and the calls for spin and friction,
// which build in both and in lite do nothing.
template <typename Simulator> static void check_scene_calls(Simulator & w) {
	const auto bob = w.add_body(RB::sphere(0.25), V(0, 0, 0), 2, body_no_gravity);
	CHECK(bob->get_mass() == 2 && !bob->has_infinite_mass() && bob->active());
	CHECK(w.add_static_box(V(-1, -1, -9), V(1, 1, -8))->has_infinite_mass());
	const auto hand = w.add_anchor_spring(bob, V(0, 0, 0), 0, 120, 20);
	hand->set_local_anchor_a(V(0, 0, 0));
	hand->set_end_point(V(0, 0, 2));
	auto run = [&] {
		for (int i = 0; i < 240; ++i)
			w.update(1.0 / 60);
	};
	run();
	CHECK(hand->get_end_point().z == 2 && std::fabs(bob->get_position().z - 2) < 0.01);
	w.remove_constraint(hand);
	bob->set_velocity(V(1, 0, 0));
	run();
	CHECK(std::fabs(bob->get_position().x - 4) < 0.05);
	bob->deactivate();
	const V at = bob->get_position();
	run();
	CHECK(!bob->active() && bob->get_position() == at);
	bob->activate();
	CHECK(bob->active());

	material<double> m;
	m.restitution = 0;
	bob->set_material(m);
	bob->set_inertia(V(1, 1, 1));
	bob->set_angular_velocity(V(0, 0, 1));
	run();
	CHECK(bob->get_angular_velocity().z == (Simulator::has_rotation ? 1 : 0));
	CHECK((bob->get_orientation_quat() == quat<double>()) == !Simulator::has_rotation);
}

// The settings: one config, its fields the same names in both, set the same way.
template <typename Simulator> static void check_config(Simulator & w) {
	auto config = w.get_config();
	CHECK(config.gravity.z == -9.81 && config.micro_collision_threshold == 1 && config.max_collision_iterations >= 1);
	config.gravity = V(0, -20, 0);
	config.micro_collision_threshold = 0.5;
	config.max_collision_iterations = 0; // clamped to 1 in both
	w.set_config(config);
	CHECK(w.get_config().gravity.y == -20 && w.get_config().gravity.z == 0);
	CHECK(w.get_config().micro_collision_threshold == 0.5 && w.get_config().max_collision_iterations == 1);
	// And given at construction.
	Simulator other(w.get_config());
	CHECK(other.get_config().gravity.y == -20 && other.get_config().micro_collision_threshold == 0.5);
	const auto ball = other.add_body(RB::sphere(0.5), V(0, 0, 0), 1);
	for (int i = 0; i < 6; ++i)
		other.update(1.0 / 60);
	CHECK(ball->get_velocity().y < -1.9 && ball->get_velocity().y > -2.1 && std::fabs(ball->get_velocity().z) < 1e-12);
}

// The level and traces: one simple_traceable, a floor at z = 0, given and traced alike.
struct floor_level : simple_traceable<double> {
	void get_bound(aa_box<double> & b) override { b = aa_box<double>(V(-100, -100, -10), V(100, 100, 0)); }
	void trace_segment(simple_trace_hit<double> & r, const segment<double> & s) override { sweep(r, s, 0); }
	void trace_solid(simple_trace_hit<double> & r, const rounded_box<double> & c, const segment<double> & s) override {
		sweep(r, s, c.half.z + c.radius);
	}
	static void sweep(simple_trace_hit<double> & r, const segment<double> & s, double reach) {
		r = {};
		const double z0 = s.origin.z - reach;
		if (s.direction.z >= 0 || z0 < 0 || z0 > -s.direction.z)
			return;
		r.hit = true;
		r.time = z0 / -s.direction.z;
		r.normal = V(0, 0, 1);
		r.user_id = 7;
	}
};

template <typename Simulator> static void check_traces(Simulator & w) {
	floor_level level;
	w.set_traceable(&level);
	w.traceable_solid()->set_restitution(0.5);
	const auto mover = w.add_body(RB::box(V(0.5, 0.5, 0.5)), V(0, 0, 3), 1, body_no_gravity);
	const auto ball = w.add_body(RB::sphere(0.5), V(5, 0, 2), 1, body_no_gravity);
	segment<double> seg;
	simple_trace_hit<double> hit;

	// The mover down onto the floor, leaving itself out: the level, halfway.
	seg.origin = V(0, 0, 3);
	seg.direction = V(0, 0, -5);
	auto what = w.trace_solid(hit, mover, seg);
	CHECK(what && what == w.traceable_solid());
	CHECK(std::fabs(hit.time - 0.5) < 1e-6 && hit.normal.z == 1 && hit.user_id == 7);
	// A point down onto the ball: the ball, a quarter of the way.
	seg.origin = V(5, 0, 5);
	seg.direction = V(0, 0, -10);
	what = w.trace_segment(hit, seg);
	CHECK(what && what == ball && !(what == w.traceable_solid()));
	CHECK(std::fabs(hit.time - 0.25) < 1e-6);
	// The same, leaving the ball out: the floor.
	what = w.trace_segment(hit, seg, ball);
	CHECK(what && what == w.traceable_solid() && std::fabs(hit.time - 0.5) < 1e-6);
	// Up into nothing: none.
	seg.direction = V(0, 0, 10);
	CHECK(!w.trace_segment(hit, seg));
	w.set_traceable(nullptr);
}

// What a simulator reported, by body.
template <typename Simulator> struct hits {
	using body = typename Simulator::solid_ptr;
	struct hit {
		body a, b;
		double speed;
		vec3<double> normal;
	};
	std::vector<hit> all;
	static void cb(void * user, const body & a, const body & b, typename Simulator::scalar_type speed,
	               const vec3<typename Simulator::scalar_type> & n) {
		static_cast<hits *>(user)->all.push_back({ a, b, scalar_cast<double>(speed), vec3_cast<double>(n) });
	}
	int between(const body & x, const body & y) const {
		int n = 0;
		for (auto & h : all)
			n += (h.a == x && h.b == y) || (h.a == y && h.b == x);
		return n;
	}
};

// touched, overlaps and the hit callback mean the same in both. T by T: a coarse scalar is
// where a body at rest loses and finds its floor again.
template <typename Simulator> static void check_triggers_and_hits(Simulator & w) {
	using T = typename Simulator::scalar_type;
	using tr = scalar_traits<T>;
	auto v = [](double x, double y, double z) { return vec3_cast<T>(V(x, y, z)); };
	auto n = [](double x) { return scalar_cast<T>(x); };
	const T dt = n(1 / 64.0);
	const auto floor = w.add_static_box(v(-10, -10, -1), v(10, 10, 0));
	const auto pad = w.add_body(rounded_box<T>::box(v(1, 1, 0.1)), v(0, 0, 0.1), T {}, body_static | body_trigger);
	const auto far_pad = w.add_body(rounded_box<T>::sphere(n(1)), v(6, 6, 1), T {}, body_trigger);
	const auto ball = w.add_body(rounded_box<T>::sphere(n(0.25)), v(0, 0, 2), tr::one());
	const auto crate = w.add_body(rounded_box<T>::box(v(0.25, 0.25, 0.25)), v(4, 0, 1), tr::one());
	ball->set_restitution(n(0.5));
	crate->set_restitution(T {});
	hits<Simulator> log;
	w.set_hit_callback(&hits<Simulator>::cb, &log);

	w.update(dt);
	CHECK(!w.touched(pad, ball) && !w.overlaps(pad, ball) && log.all.empty());
	int first_touch = -1, last_hit = -1;
	for (int i = 1; i < 640; ++i) {
		const size_t before = log.all.size();
		w.update(dt);
		if (w.touched(pad, ball) && first_touch < 0)
			first_touch = i;
		if (log.all.size() > before)
			last_hit = i;
		CHECK(w.touched(pad, ball) || !w.overlaps(pad, ball)); // the tick's end is one of the moments
		CHECK(!w.touched(pad, crate) && !w.touched(far_pad, ball) && !w.touched(pad, floor));
	}
	// The ball fell 1.55 m to the pad (36 ticks) and bounced on the floor under it; then it lay
	// still in the pad (asleep, in hop), which goes on being touched, and no hits come of that.
	CHECK(first_touch >= 34 && first_touch <= 38);
	CHECK(w.touched(pad, ball) && w.overlaps(pad, ball) && w.overlaps(ball, pad));
	CHECK(log.between(ball, floor) >= 2 && log.between(ball, floor) <= 12);
	CHECK(log.between(crate, floor) >= 1 && log.between(crate, floor) <= 2);
	CHECK(last_hit < 320);
	CHECK(log.between(pad, ball) == 0); // a trigger isn't hit
	if (!log.all.empty()) {
		// The crate's 0.75 m fall ends first, at √(2·9.81·0.75) = 3.8 m/s.
		const auto & h = log.all.front();
		CHECK(h.a == crate && h.b == floor && h.normal.z > 0.99);
		CHECK(std::fabs(h.speed - 3.84) < 0.25);
	}

	// Woken, it isn't hit by what it lay on.
	log.all.clear();
	ball->deactivate();
	w.update(dt);
	CHECK(w.touched(pad, ball));
	ball->activate();
	for (int i = 0; i < 64; ++i)
		w.update(dt);
	CHECK(log.all.empty());

	// Moved away it touches it no more, and landing again is a new impact.
	crate->set_position(v(4, 0, 2));
	ball->set_position(v(-4, 0, 1));
	ball->set_velocity(v(0, 0, 0));
	w.update(dt);
	CHECK(!w.touched(pad, ball) && !w.overlaps(pad, ball));
	for (int i = 0; i < 64; ++i)
		w.update(dt);
	CHECK(log.between(ball, floor) >= 1 && log.between(crate, floor) >= 1);

	w.set_hit_callback(nullptr, nullptr);
}

// The level is traceable_solid() to a hit callback.
template <typename Simulator> static void check_level_hits(Simulator & w) {
	floor_level level;
	w.set_traceable(&level);
	const auto ball = w.add_body(RB::sphere(0.5), V(0, 0, 2), 1);
	hits<Simulator> log;
	w.set_hit_callback(&hits<Simulator>::cb, &log);
	for (int i = 0; i < 60; ++i)
		w.update(1 / 64.0);
	CHECK(log.between(ball, w.traceable_solid()) == 1);
	w.set_traceable(nullptr);
}

// hop's own: a turned trigger, a manager, bodies removed by a callback, and more impacts in
// a tick than the queue first has room for.
static void check_hop_triggers_and_hits() {
	using sim = hop::simulator<double>;
	for (int mode = 0; mode < 2; ++mode) {
		bvh_manager<double> bvh; // outlives the simulator
		simulator_config<double> c;
		c.default_contact_mode = mode ? contact_mode::sweep_slide : contact_mode::speculative;
		sim w(c);
		w.set_manager(&bvh);
		const auto floor = w.add_static_box(V(-50, -50, -1), V(50, 50, 0));
		// A plank turned 45° about z: it reaches along the diagonal and not beside it.
		auto zone = w.add_body(RB::box(V(3, 0.2, 0.5)), V(0, 0, 0.5), 0, body_trigger);
		zone->set_orientation_from_quat(quat<double>(0, 0, std::sin(0.39269908169872414), std::cos(0.39269908169872414)));
		auto on = w.add_body(RB::sphere(0.25), V(1.5, 1.5, 0.25), 1), off = w.add_body(RB::sphere(0.25), V(2, 0, 0.25), 1);
		w.update(1 / 64.0);
		CHECK(w.touched(zone, on) && !w.touched(zone, off));
		w.remove_solid(on);
		CHECK(!w.touched(zone, on));
		w.remove_solid(zone);
		CHECK(!w.touched(zone, off));

		// Two capsules crossed deep at their middles, neither moving.
		auto p = w.add_body(RB::capsule(0, 1, 0.1), V(20, 0, 5), 0, body_trigger);
		auto q = w.add_body(RB::capsule(1, 1, 0.1), V(20, 0, 5.05), 0, body_trigger);
		CHECK(w.overlaps(p, q) && w.overlaps(q, p));
		q->set_position(V(20, 0, 5.3));
		CHECK(!w.overlaps(p, q));

		std::vector<sim::solid_ptr> rain;
		for (int i = 0; i < 100; ++i)
			rain.push_back(w.add_body(RB::sphere(0.25), V(i % 10 * 2 - 30, i / 10 * 2 - 30, 1), 1));
		struct ctx {
			sim * w;
			int n = 0;
		} ctx { &w };
		w.set_hit_callback(
		    [](void * user, const sim::solid_ptr & a, const sim::solid_ptr & b, double, const V &) {
			    auto * c = static_cast<struct ctx *>(user);
			    ++c->n;
			    CHECK(a && b);
			    c->w->remove_solid(a); // whatever lands is gone
		    },
		    &ctx);
		const size_t before = w.get_solids().size();
		for (int i = 0; i < 64; ++i)
			w.update(1 / 64.0);
		CHECK(ctx.n >= 100 && w.get_solids().size() == before - ctx.n);
		CHECK(w.get_solids().front() == floor);
		w.set_manager(nullptr);
	}
}

int main() {
	std::printf("one game in both engines:\n");
	lite::simulator<double, 8, 4> lw;
	check_scene(lw, "lite");
	simulator<double, double> sim;
	check_scene(sim, "simulator");

	std::printf("links and gravity in both engines:\n");
	lite::simulator<double, 8, 4> lw2;
	check_links(lw2, "lite");
	simulator<double, double> sim2;
	check_links(sim2, "simulator");

	std::printf("moved links, sleep and spin in both engines\n");
	lite::simulator<double, 8, 4> lw5;
	check_scene_calls(lw5);
	simulator<double, double> sim5;
	check_scene_calls(sim5);

	std::printf("settings in both engines\n");
	lite::simulator<double, 8, 4> lw4;
	check_config(lw4);
	simulator<double, double> sim4;
	check_config(sim4);

	std::printf("the level and traces in both engines\n");
	lite::simulator<double, 8, 4, true> lw3;
	check_traces(lw3);
	simulator<double, double> sim3;
	check_traces(sim3);

	std::printf("triggers and hits in both engines\n");
	auto triggers_and_hits = [](auto zero) {
		using T = decltype(zero);
		lite::simulator<T, 8, 1> l;
		check_triggers_and_hits(l);
		for (const auto mode : { contact_mode::speculative, contact_mode::sweep_slide }) {
			simulator_config<T> c;
			c.default_contact_mode = mode;
			simulator<T> s(c);
			check_triggers_and_hits(s);
		}
	};
	triggers_and_hits(double {});
	triggers_and_hits(float {});
	triggers_and_hits(fixed16 {});
	triggers_and_hits(fixed8 {});
	lite::simulator<double, 8, 1, true> lw6;
	check_level_hits(lw6);
	simulator<double> sim6;
	check_level_hits(sim6);
	check_hop_triggers_and_hits();

	// A rope's default stiffness fits in the type: fixed8 can't hold 400.
	{
		using F = fixed8;
		using FV = vec3<F>;
		simulator<F, F> s8;
		const auto bob = s8.add_body(rounded_box<F>::sphere(F::from_milli(250)), FV(F {}, F {}, F::from_int(8)), F::from_int(1));
		const auto r = s8.add_anchor_rope(bob, FV(F {}, F {}, F::from_int(10)), F::from_int(2));
		CHECK(r->get_spring_constant() > F {} && r->get_spring_constant() <= scalar_traits<F>::default_max_position_component());
		CHECK(r->get_damping_constant() > F {});
		simulator<double, double> heavy;
		const auto anvil = heavy.add_body(RB::sphere(0.25), V(0, 0, 8), 4);
		CHECK(std::fabs(heavy.add_anchor_rope(anvil, V(0, 0, 10), 2)->get_spring_constant() - 1600) < 1e-9);
	}

	// A rounded box with two or more half extents is a lite body but no hop shape.
	CHECK(lw.add_body(RB { V(0.5, 0.5, 0.5), 0.1 }, V(0, 0, 5), 1));
	CHECK(!sim.add_body(RB { V(0.5, 0.5, 0.5), 0.1 }, V(0, 0, 5), 1));

	// A lite solid is its index wherever one is taken, and none when the simulator is full.
	lite::simulator<double, 2, 1> small;
	const auto a = small.add_body(RB::sphere(1), V(0, 0, 0), 1);
	const auto b = small.add_body(RB::sphere(1), V(3, 0, 0), 1);
	CHECK(a == 0 && b == 1 && a && b);
	const auto ab = small.add_spring(a, b, 3, 10);
	CHECK(ab == 0 && ab && small.get_constraint(0)->get_rest_length() == 3);
	CHECK(!small.add_rope(a, b, 3)); // one link only
	CHECK(small.get_position(b).x == 3);
	const uint8_t kept = b;
	CHECK(small.get_solid(kept)->get_position().x == 3);
	const auto full = small.add_body(RB::sphere(1), V(6, 0, 0), 1);
	CHECK(!full && full == small.none);

	if (failures) {
		std::printf("%d check(s) failed.\n", failures);
		return 1;
	}
	std::printf("All lite swap tests passed.\n");
	return 0;
}
