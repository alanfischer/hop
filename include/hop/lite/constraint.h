#pragma once

// hop::lite::constraint: a link, as a lite simulator hands it out. Part of hop/lite.h.

#include <cstdint>
#include <hop/math/vec3.h>
#include <hop/lite/config.h>
#include <hop/lite/solid.h>

namespace hop {
namespace lite {

// A link of a simulator, as add_spring and the rest give it: the simulator and the link's
// index, as a lite::solid is a body's. It stands where a hop::simulator hands out a constraint (a
// std::shared_ptr<hop::constraint>), with the methods of hop::constraint's that lite has,
// under the same names, and an operator-> to itself. It converts to the link's index.
template <typename Simulator> class constraint {
public:
	using scalar_type = typename Simulator::scalar_type;
	using type = link_type; // hop::constraint::type's counterpart: spring or rope

	// No link: as a null std::shared_ptr. Its index is Simulator::none.
	constraint() = default;
	constraint(Simulator * sim, uint8_t l) : sim_(sim), l_(l) {}

	explicit operator bool() const { return l_ != Simulator::none; }
	operator uint8_t() const { return l_; }
	const constraint * operator->() const { return this; }

	type get_type() const { return sim_->get_link_type(l_); }
	lite::solid<Simulator> get_start_solid() const { return sim_->get_solid(sim_->link_body_a(l_)); }
	// No body (an empty solid) for a link to a fixed point, as hop's nullptr.
	lite::solid<Simulator> get_end_solid() const { return sim_->get_solid(sim_->link_body_b(l_)); }
	// The fixed point a link to one ends at; zero for a link between bodies, as in hop.
	vec3<scalar_type> get_end_point() const { return sim_->link_anchor(l_); }
	scalar_type get_rest_length() const { return sim_->link_rest_length(l_); }
	scalar_type get_spring_constant() const { return sim_->link_stiffness(l_); }
	scalar_type get_damping_constant() const { return sim_->link_damping(l_); }
	// Moves the fixed point; a link between bodies lets go of its second one for it, as hop's.
	void set_end_point(const vec3<scalar_type> & p) const { sim_->set_link_anchor(l_, p); }

	// hop's, for what lite hasn't got: see the list at the top of hop/lite.h.
	void set_local_anchor_a(const vec3<scalar_type> &) const {}
	void set_local_anchor_b(const vec3<scalar_type> &) const {}
	vec3<scalar_type> get_local_anchor_a() const { return {}; }
	vec3<scalar_type> get_local_anchor_b() const { return {}; }

private:
	Simulator * sim_ = nullptr;
	uint8_t l_ = Simulator::none;
};

} // namespace lite
} // namespace hop
