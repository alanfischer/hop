// playground.h — the world behind the web playground (web/index.html), without the
// browser: a scene from examples/scenes.h that you can grab bodies in and throw balls
// into, on hop::simulator in any built position/rotation scalar pairing, or on
// hop::lite::simulator in any built scalar. web/playground_bindings.cpp hands it to
// JavaScript; it builds natively too, for testing (tests/test_playground.cpp).
//
// Both engines run the same code: lite ignores what is asked of it that it hasn't got (spin,
// friction: see hop/lite.h). What does differ is in engine_traits, below.
//
// Every scene runs in one contact_mode, speculative or sweep_slide (the page's menu),
// in ticks of 1/64 s. A fixed body with an angular velocity (the turntable) is turned
// by it each tick, as a kinematic mover: hop carries what rests on it, and the world
// turns the body itself.

#pragma once

#include <cmath>
#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <hop/lite.h>
#include <memory>
#include <vector>

#include "scenes.h"

namespace playground {

constexpr double dt = 1.0 / 64;

// The contact modes in menu order (modeNames() hands the names to the page). None of
// the scenes holds a rigid constraint, the one thing that needs speculative.
inline const hop::contact_mode modes[] = { hop::contact_mode::speculative, hop::contact_mode::sweep_slide };
inline const char * const mode_names[] = { "speculative", "sweep & slide" };

// The scenes in menu order (sceneNames() hands the names to the page).
enum scene_id { tower, pile, tumble, bounce, turntable, spinners };
inline const char * const scene_names[] = { "tower", "pile", "tumble", "bounce", "turntable", "spinners" };

// How far from the scene's centre, along any axis, a body may go before it is parked:
// past every scene's walls, and well inside fixed8's ±128 m.
constexpr double reach = 30;

// The engines in menu order (engineNames() hands the names to the page).
enum engine_id { engine_hop, engine_lite };
inline const char * const engine_names[] = { "hop", "hop::lite" };

constexpr int max_balls = 24; // past this the oldest ball is thrown again

// lite with room for the largest scene, the pile (5 walls and 216 bodies), and every ball;
// and for the bounce scene's 4 links and the grip.
template <typename T> using lite_simulator = hop::lite::simulator<T, 5 + 216 + max_balls, 5>;

// What the two engines don't share: a manager and contact modes, hop's; and how to walk the
// links and a body's shapes, which a hop::simulator keeps and lite makes on request.
template <typename Sim> struct engine_traits;
template <typename T, typename Q> struct engine_traits<hop::simulator<T, Q>> {
	using Sim = hop::simulator<T, Q>;
	hop::bvh_manager<T, Q> bvh;
	void setup(Sim & sim, int mode) {
		sim.set_manager(&bvh);
		auto c = sim.get_config();
		c.default_contact_mode = modes[mode == 1 ? 1 : 0];
		sim.set_config(c);
	}
	static const auto & constraints(Sim & sim) { return sim.get_constraints(); }
	static const auto & shapes(const typename Sim::solid_class & b) { return b.get_shapes(); }
};
template <typename T, int B, int L, bool G> struct engine_traits<hop::lite::simulator<T, B, L, G>> {
	using Sim = hop::lite::simulator<T, B, L, G>;
	void setup(Sim &, int) {}
	static std::vector<typename Sim::constraint_ptr> constraints(Sim & sim) {
		std::vector<typename Sim::constraint_ptr> out;
		for (int l = 0; l < sim.link_count(); ++l)
			if (sim.get_link_type(l) != Sim::constraint_type::none)
				out.push_back(sim.get_constraint(l));
		return out;
	}
	static auto shapes(const typename Sim::solid_ptr & b) { return std::vector { hop::make_shape<T, T>(b.get_rounded_box()) }; }
};

template <typename Sim> struct world {
	using T = typename Sim::scalar_type;
	using Q = typename Sim::rotation_type;
	using solid_ptr = typename Sim::solid_ptr;
	using constraint_ptr = typename Sim::constraint_ptr;

	engine_traits<Sim> engine; // declared before sim, so its manager outlives it
	Sim sim;
	scenes::scene<Sim> sc; // its bodies, statics first, then every ball thrown
	double time = 0;
	std::vector<char> on_pad; // by index in sc.bodies: did it touch sc.pad during the last step()?

	std::vector<int> balls; // indices into sc.bodies, oldest first
	constraint_ptr grip;    // the spring a dragged body hangs on
	int held = -1;          // that body's index in sc.bodies

	// The pile keeps the simulator's default gravity, -9.81 as headless_fingerprint has it.
	// `mode` indexes modes[]; every body, the balls thrown later too, inherits it. lite has none.
	explicit world(int scene, int mode = 0) {
		engine.setup(sim, mode);
		switch (scene) {
		case pile: sc = scenes::build_mixed_pile(sim); break;
		case tumble: sc = scenes::build_tumble(sim); break;
		case bounce: sc = scenes::build_bounce(sim); break;
		case turntable: sc = scenes::build_turntable(sim); break;
		case spinners: sc = scenes::build_spinners(sim); break;
		default: sc = scenes::build_tower(sim); break;
		}
	}

	void step(int n) {
		on_pad.assign(sc.bodies.size(), 0);
		for (int i = 0; i < n; ++i) {
			turn_kinematic();
			sim.update(scenes::num<T>(dt));
			time += dt;
			if (sc.pad)
				for (size_t b = sc.first_dynamic; b < sc.bodies.size(); ++b)
					on_pad[b] |= sim.touched(sc.pad, sc.bodies[b]);
			park_strays();
		}
	}

	template <typename Solid> static bool beyond_reach(const Solid & b) {
		const auto p = hop::vec3_cast<double>(b.get_position());
		return std::fabs(p.x) > reach || std::fabs(p.y) > reach || std::fabs(p.z) > reach;
	}

	// Puts to sleep whatever has left the scene (fallen off, or drifting in zero
	// gravity) before it goes far enough to wrap round a fixed-point range. Nothing out
	// there wakes it; the page hides it.
	void park_strays() {
		for (int i = sc.first_dynamic; i < static_cast<int>(sc.bodies.size()); ++i) {
			auto & b = sc.bodies[i];
			if (b->active() && beyond_reach(*b)) {
				let_go_of(i);
				b->deactivate();
			}
		}
	}

	// Turns each fixed body with an angular velocity by that velocity over one tick. (In lite
	// none has one.)
	void turn_kinematic() {
		for (int i = 0; i < sc.first_dynamic; ++i) {
			const auto & s = sc.bodies[i];
			const auto w = hop::vec3_cast<double>(s->get_angular_velocity());
			if (hop::length(w) == 0)
				continue; // a plain static: leave its orientation untouched
			scenes::spin_reference turn { scenes::orientation(*s) };
			turn.step(w, dt);
			s->set_orientation_from_quat(hop::quat_cast<Q>(turn.q));
		}
	}

	// A ball from `from` along `dir` (any length) at `speed` m/s: a new one, or once
	// there are max_balls, the oldest again. Returns its index in sc.bodies.
	int throw_ball(const hop::vec3<double> & from, const hop::vec3<double> & dir, double speed) {
		solid_ptr b;
		int index;
		if (static_cast<int>(balls.size()) < max_balls) {
			const double r = 0.25, mass = 2, inertia = 0.4 * mass * r * r;
			b = sim.add_body(hop::rounded_box<T>::sphere(scenes::num<T>(r)), hop::vec3_cast<T>(from), scenes::num<T>(mass));
			b->set_inertia(scenes::v3<T>(inertia, inertia, inertia));
			b->set_material(scenes::surface<T>(0.3, 0.5, 0.4));
			index = static_cast<int>(sc.bodies.size());
			sc.bodies.push_back(b);
		} else {
			index = balls.front();
			balls.erase(balls.begin());
			b = sc.bodies[index];
			let_go_of(index);
			b->set_angular_velocity(hop::vec3<Q>());
		}
		balls.push_back(index);
		b->set_position(hop::vec3_cast<T>(from));
		b->set_velocity(hop::vec3_cast<T>(dir * (speed / hop::length(dir))));
		b->activate();
		return index;
	}

	// Hangs body `index` by the point `at` (world) on a spring whose other end follows
	// drag(). Fixed bodies can't be grabbed. Returns whether it took hold.
	bool grab(int index, const hop::vec3<double> & at) {
		release();
		if (index < 0 || index >= static_cast<int>(sc.bodies.size()) || sc.bodies[index]->has_infinite_mass())
			return false;
		const auto & b = sc.bodies[index];
		// The anchor in the body's frame: Rᵀ (at − position).
		hop::vec3<double> rel;
		hop::sub(rel, at, hop::vec3_cast<double>(b->get_position()));
		hop::mat3<double> R;
		hop::set_mat3_from_quat(R, scenes::orientation(*b));
		hop::vec3<double> local;
		hop::mul_transposed(local, R, rel);
		// Stiff enough to lift what it holds, damped near critically, both per kilogram.
		const double mass = hop::scalar_cast<double>(b->get_mass());
		grip = sim.add_anchor_spring(b, hop::vec3_cast<T>(at), T {}, scenes::num<T>(60 * mass), scenes::num<T>(10 * mass));
		grip->set_local_anchor_a(hop::vec3_cast<T>(local));
		held = index;
		return true;
	}

	void drag(const hop::vec3<double> & to) {
		if (grip)
			grip->set_end_point(hop::vec3_cast<T>(to));
	}

	void release() {
		if (grip)
			sim.remove_constraint(grip);
		grip = {};
		held = -1;
	}

	// Releases the grip if it holds body `index`.
	void let_go_of(int index) {
		if (held == index)
			release();
	}

	// Every constraint, the grip last.
	decltype(auto) constraints() { return engine.constraints(sim); }
};

} // namespace playground
