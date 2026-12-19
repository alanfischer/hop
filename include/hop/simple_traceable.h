#pragma once

#include <cstdint>
#include <hop/math/aa_box.h>
#include <hop/math/rounded_box.h>
#include <hop/math/segment.h>
#include <hop/math/vec3.h>

namespace hop {

// The first contact found by a sweep: when (fraction of the move), and the surface
// normal there (pointing out of the obstacle, toward the swept point).
template <typename T> struct sweep_hit {
	T time {};
	vec3<T> normal;
	T depth {}; // > 0 when the point started inside, by this much
	bool hit = false;
};

// A sweep_hit and what it hit. (Not in sweep_hit itself, which hop::lite's bodies' sweeps
// copy about: on the 6502 every byte of it costs.)
template <typename T> struct trace_hit : sweep_hit<T> {
	uintptr_t user_id = 0; // whatever the traceable names the feature by; 0 on a body
};

// Static geometry, in the smallest form hop takes: hop::traceable (hop/traceable.h) with
// everything optional cut away. Write a level this way and a hop::shape takes it as is
// (shape(simple_traceable *)), and so does hop::lite's world (lite::traceable is this):
//   - one hit a trace: no out[] or max_out, and no margin;
//   - fixed at its solid's position, unrotated: no position or orientation;
//   - the mover a rounded_box rather than a solid;
//   - no query: every mover meets all of it;
//   - the result a trace_hit (a sweep_hit and a user_id) rather than a collision.
// Otherwise its rules are hop::traceable's. time is a fraction of seg, normal points out
// of the geometry, and hit says whether there was one. A trace that starts inside reports
// time 0 and sets depth, how far along normal is out. One that starts inside a surface and
// moves out of it, or along it, is not blocked by it. On a hit, set user_id to whatever
// names the feature hit (a hull, a cell, a surface); hop never reads it.
//
// A hop::simulator fills in the rest: a mover is its shape as a rounded box
// (hop/math/rounded_box.h); a margin grows its radius; point and impact follow from the
// hit. See simple_traceable_adapter.h for what it gives up against a full traceable.
//
// get_bound may be read once, when the geometry is added: keep it fixed.
template <typename T> class simple_traceable {
public:
	virtual ~simple_traceable() = default;
	virtual void get_bound(aa_box<T> & result) = 0;
	// A point moving along seg: raycasts. seg.direction is never zero.
	virtual void trace_segment(trace_hit<T> & result, const segment<T> & seg) = 0;
	// Mover c, its centre at seg.origin, moving along seg.direction. The direction may
	// be zero: then only whether c overlaps the geometry there.
	virtual void trace_solid(trace_hit<T> & result, const rounded_box<T> & c, const segment<T> & seg) = 0;
};

} // namespace hop
