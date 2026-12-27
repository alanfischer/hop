#pragma once

// hop::lite::solid: a body, as a lite simulator hands it out. Part of hop/lite.h.

#include <cstdint>
#include <hop/math/vec3.h>
#include <hop/math/quat.h>
#include <hop/math/rounded_box.h>
#include <hop/material.h>

namespace hop {
namespace lite {

// A body of a simulator, as add_body gives it: the simulator and the body's index, whose
// methods read and write the body's slots in the simulator's arrays. It stands where a hop::simulator
// hands out a solid (a std::shared_ptr<hop::solid>), with the methods of hop::solid's that
// lite has, under the same names, and an operator-> to itself; so `b->set_velocity(v)` and
// `if (!b)` read the same in a game written for either.
//
// Where they differ: the getters return a copy (lite keeps a body's x, y and z in three
// arrays, so there is nothing to refer to), so a body's position read before an update is
// where it was, not where it is. A body is never removed, so a solid stays good as long as
// its simulator. It converts to the body's index, so it goes wherever one does: the
// simulator's own get_position(i) and the like, add_spring, a game's uint8_t.
//
// Copied about, it is a pointer and a byte; it compiles away where it is only passed to
// something inlined. On the 6502, keep a body as its index, and make a solid of it
// (simulator::get_solid) where its methods are wanted.
template <typename Simulator> class solid {
public:
	using scalar_type = typename Simulator::scalar_type;

	// No body: as a null std::shared_ptr. Its index is Simulator::none.
	solid() = default;
	solid(Simulator * sim, uint8_t i) : sim_(sim), i_(i) {}

	explicit operator bool() const { return i_ != Simulator::none; }
	operator uint8_t() const { return i_; }
	// A solid is its own pointer: b->get_position() as for a hop::solid's shared_ptr.
	const solid * operator->() const { return this; }
	const solid & operator*() const { return *this; }

	vec3<scalar_type> get_position() const { return sim_->get_position(i_); }
	void set_position(const vec3<scalar_type> & p) const { sim_->set_position(i_, p); }
	vec3<scalar_type> get_velocity() const { return sim_->get_velocity(i_); }
	void set_velocity(const vec3<scalar_type> & v) const { sim_->set_velocity(i_, v); }
	void set_restitution(scalar_type e) const { sim_->set_restitution(i_, e); }
	rounded_box<scalar_type> get_rounded_box() const { return sim_->get_shape(i_); }
	// From its reciprocal, which is what lite keeps: in fixed point, to its rounding. As
	// hop's, -1 for an immovable body.
	scalar_type get_mass() const { return sim_->get_mass(i_); }
	bool has_infinite_mass() const { return sim_->has_infinite_mass(i_); }

	// Asleep, a body stays where it is, at rest and still an obstacle, until activate(), a
	// new position or velocity, or a hit wakes it: hit, it moves off from the next update.
	// Unlike hop's, a lite body never falls asleep by itself, and one it is linked to doesn't
	// wake it.
	bool active() const { return sim_->active(i_); }
	void activate() const { sim_->activate(i_); }
	void deactivate() const { sim_->deactivate(i_); }

	// hop's, for what lite hasn't got: see the list at the top of hop/lite.h.
	void set_material(const material<scalar_type> & m) const { set_restitution(m.restitution); }
	void set_inertia(const vec3<scalar_type> &) const {}
	void set_angular_velocity(const vec3<scalar_type> &) const {}
	vec3<scalar_type> get_angular_velocity() const { return {}; }
	void set_orientation_from_quat(const quat<scalar_type> &) const {}
	quat<scalar_type> get_orientation_quat() const { return {}; }

private:
	Simulator * sim_ = nullptr;
	uint8_t i_ = Simulator::none;
};

} // namespace lite
} // namespace hop
