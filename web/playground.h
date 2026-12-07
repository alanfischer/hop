// playground.h — the world behind the web playground (web/index.html), without the
// browser: a scene from examples/scenes.h that you can grab bodies in and throw balls
// into, in any built position/rotation scalar pairing. web/playground_bindings.cpp
// hands it to JavaScript; it builds natively too, for testing.
//
// Every scene runs in contact_mode::speculative, ticks of 1/64 s. A fixed body with an
// angular velocity (the turntable) is turned by it each tick, as a kinematic mover:
// hop carries what rests on it, and the world turns the body itself.

#pragma once

#include <hop/bvh_manager.h>
#include <hop/hop.h>
#include <memory>
#include <vector>

#include "scenes.h"

namespace playground {

constexpr double dt = 1.0 / 64;

// The scenes in menu order.
enum scene_id { tower, pile, tumble, bounce, turntable, spinners, scene_count };
inline const char * const scene_names[] = { "tower", "pile", "tumble", "bounce", "turntable", "spinners" };

template <typename T, typename Q> struct world {
	using Sim = hop::simulator<T, Q>;
	using solid_ptr = std::shared_ptr<hop::solid<T, Q>>;
	using constraint_t = hop::constraint<T, Q>;

	hop::bvh_manager<T, Q> bvh; // declared before sim, so it outlives it
	Sim sim;
	std::vector<solid_ptr> bodies; // the scene's, statics first, then every ball thrown
	int first_dynamic = 0;
	double time = 0;

	static constexpr int max_balls = 24; // past this the oldest ball is thrown again
	std::vector<int> balls;              // indices into bodies, oldest first
	std::shared_ptr<constraint_t> grip;  // the spring a dragged body hangs on

	explicit world(int scene) {
		sim.set_manager(&bvh);
		auto c = sim.get_config();
		c.default_contact_mode = hop::contact_mode::speculative;
		sim.set_config(c);
		scenes::scene<Sim> sc;
		switch (scene) {
		case pile: sc = scenes::build_mixed_pile(sim); break;
		case tumble: sc = scenes::build_tumble(sim); break;
		case bounce: sc = scenes::build_bounce(sim); break;
		case turntable: sc = scenes::build_turntable(sim); break;
		case spinners: sc = scenes::build_spinners(sim); break;
		default: sc = scenes::build_tower(sim); break;
		}
		if (scene == pile) // build_mixed_pile leaves gravity to the caller
			sim.set_gravity(scenes::v3<T>(0, 0, -9.81));
		bodies = sc.bodies;
		first_dynamic = sc.first_dynamic;
	}

	void step(int n) {
		for (int i = 0; i < n; ++i) {
			turn_kinematic();
			sim.update(scenes::num<T>(dt));
			time += dt;
			park_fallen();
		}
	}

	// Puts to sleep whatever has fallen off the scene, before it falls far enough to
	// wrap round a fixed-point range (fixed8 holds ±128 m). Nothing down there wakes it.
	void park_fallen() {
		const T floor = scenes::num<T>(-20);
		for (int i = first_dynamic; i < static_cast<int>(bodies.size()); ++i) {
			auto & b = bodies[i];
			if (b->active() && b->get_position().z < floor) {
				if (grip && grip->get_start_solid() == b.get())
					release();
				b->deactivate();
			}
		}
	}

	// Turns each fixed body with an angular velocity by that velocity over one tick.
	void turn_kinematic() {
		for (int i = 0; i < first_dynamic; ++i) {
			auto & s = *bodies[i];
			const hop::vec3<double> w = hop::vec3_cast<double>(s.get_angular_velocity());
			const double rate = hop::length(w);
			if (rate == 0)
				continue;
			hop::quat<double> turn, q;
			hop::set_quat_from_axis_angle(turn, hop::vec3<double>(w.x / rate, w.y / rate, w.z / rate), rate * dt);
			hop::mul(q, turn, scenes::orientation(s));
			s.set_orientation_from_quat(hop::quat_cast<Q>(q));
		}
	}

	// A ball from `from` along `dir` (any length) at `speed` m/s: a new one, or once
	// there are max_balls, the oldest again. Returns its index in bodies.
	int throw_ball(const hop::vec3<double> & from, const hop::vec3<double> & dir, double speed) {
		solid_ptr b;
		int index;
		if (static_cast<int>(balls.size()) < max_balls) {
			b = std::make_shared<hop::solid<T, Q>>();
			const double r = 0.25, mass = 2;
			b->set_mass(scenes::num<T>(mass));
			b->set_inertia(scenes::v3<T>(0.4 * mass * r * r, 0.4 * mass * r * r, 0.4 * mass * r * r));
			hop::material<T> m;
			m.restitution = scenes::num<T>(0.3);
			m.static_friction = scenes::num<T>(0.5);
			m.dynamic_friction = scenes::num<T>(0.4);
			b->set_material(m);
			b->add_shape(std::make_shared<hop::shape<T, Q>>(hop::sphere<T>(scenes::num<T>(r))));
			index = static_cast<int>(bodies.size());
			bodies.push_back(b);
			sim.add_solid(b);
		} else {
			index = balls.front();
			balls.erase(balls.begin());
			b = bodies[index];
			if (grip && grip->get_start_solid() == b.get())
				release();
			b->set_angular_velocity(hop::vec3<Q>());
		}
		balls.push_back(index);
		const double len = hop::length(dir);
		b->set_position(hop::vec3_cast<T>(from));
		b->set_velocity(hop::vec3_cast<T>(hop::vec3<double>(dir.x / len * speed, dir.y / len * speed, dir.z / len * speed)));
		b->activate();
		return index;
	}

	// Hangs body `index` by the point `at` (world) on a spring whose other end follows
	// drag(). Fixed bodies can't be grabbed. Returns whether it took hold.
	bool grab(int index, const hop::vec3<double> & at) {
		release();
		if (index < 0 || index >= static_cast<int>(bodies.size()) || bodies[index]->has_infinite_mass())
			return false;
		auto & b = bodies[index];
		// The anchor in the body's frame: Rᵀ (at − position).
		hop::vec3<double> rel;
		hop::sub(rel, at, hop::vec3_cast<double>(b->get_position()));
		hop::mat3<double> R;
		hop::set_mat3_from_quat(R, scenes::orientation(*b));
		hop::vec3<double> local;
		hop::mul_transposed(local, R, rel);
		// Stiff enough to lift what it holds, damped near critically, both per kilogram.
		const double mass = hop::scalar_cast<double>(b->get_mass());
		grip = std::make_shared<constraint_t>(b, hop::vec3_cast<T>(at));
		grip->set_type(constraint_t::type::spring);
		grip->set_local_anchor_a(hop::vec3_cast<T>(local));
		grip->set_rest_length(T {});
		grip->set_spring_constant(scenes::num<T>(60 * mass));
		grip->set_damping_constant(scenes::num<T>(10 * mass));
		sim.add_constraint(grip);
		return true;
	}

	void drag(const hop::vec3<double> & to) {
		if (grip)
			grip->set_end_point(hop::vec3_cast<T>(to));
	}

	void release() {
		if (grip)
			sim.remove_constraint(grip);
		grip.reset();
	}
};

} // namespace playground
