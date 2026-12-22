#pragma once

#include <hop/scalar_traits.h>

namespace hop {

// How two contacting bodies' coefficients of restitution are combined into the
// single COR used to resolve the contact. Each body carries its own mode; when
// the two differ, the higher-precedence one governs, precedence being ascending
// enum order (the numerically larger enumerator wins).
//
// Precedence is asymmetric, so a lower mode is NOT an absolute per-body
// guarantee: a `minimum`/COR-0 body still bounces fully off a `maximum`/COR-1
// partner (resolved cor = max(0, 1) = 1). Only `maximum`, as the top mode,
// always wins. To force behavior regardless of the partner, set `maximum` for
// bouncy; for damped, set `minimum` and keep partners off `multiply`/`maximum`.
enum class restitution_combine { average, minimum, multiply, maximum };

// A body's surface response: how it bounces and grips. A value type, so a scene
// can define one per surface kind and hand it to every body made of it:
//
//   hop::material<T> rubber;
//   rubber.restitution = tr::from_milli(800);
//   rubber.combine = hop::restitution_combine::maximum;
//   for (auto & b : balls) b->set_material(rubber);
//
// The defaults are a new solid's. At a contact the two bodies' frictions are
// averaged and their restitutions combined per restitution_combine (above).
template <typename T> struct material {
	T restitution = scalar_traits<T>::half();
	restitution_combine combine = restitution_combine::average;
	T static_friction = scalar_traits<T>::half();
	T dynamic_friction = scalar_traits<T>::half();
	// Resistance to SPIN at a contact, for the shapes a manifold cannot help. A sphere
	// resting on a floor touches at exactly one point and always will; no clipping
	// scheme changes that, and that single point hands out a corner-lever impulse every
	// tick. This is the standard treatment and the only thing that stops a ball rolling
	// forever on flat ground: a torque opposing the relative spin at the contact, bounded
	// by mu_roll*N*r and able only to REMOVE spin, never reverse it. Zero by default.
	T rolling_friction = T {};
};

} // namespace hop
