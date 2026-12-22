#pragma once

#include <cstdint>
#include <hop/math/aa_box.h>
#include <hop/math/rounded_box.h>
#include <hop/math/segment.h>
#include <hop/math/vec3.h>

// Optional, not in hop.h. Includes no collision or simulator code, so hop::lite can use it.

namespace hop {

// What a simple_traceable's trace found: when (fraction of the move), and the surface
// normal there (pointing out of the obstacle, toward the swept point). A full traceable
// fills a collision instead.
template <typename T> struct simple_sweep_hit {
	T time {};
	vec3<T> normal;
	T depth {}; // > 0 when the point started inside, by this much
	bool hit = false;
};

// A simple_sweep_hit and what it hit. (Not in simple_sweep_hit itself, which hop::lite's
// bodies' sweeps copy about: on the 6502 every byte of it costs.)
template <typename T> struct simple_trace_hit : simple_sweep_hit<T> {
	uintptr_t user_id = 0; // whatever the traceable names the feature by; 0 on a body
};

// Static geometry, in the smallest form hop takes: hop::traceable (hop/traceable.h) with
// everything optional cut away. hop::lite's simulator takes it as is (lite::traceable is this),
// and a hop::simulator through make_traceable (simple_traceable_adapter.h), so one level
// serves both:
//   - one hit a trace: no out[] or max_out, and no margin;
//   - fixed at its solid's position, unrotated: no position or orientation;
//   - the mover a rounded_box rather than a solid;
//   - no query: every mover meets all of it;
//   - the result a simple_trace_hit rather than a collision.
// Otherwise its rules are hop::traceable's. time is a fraction of seg, normal points out
// of the geometry, and hit says whether there was one. A trace that starts inside reports
// time 0 and sets depth, how far along normal is out. One that starts inside a surface and
// moves out of it, or along it, is not blocked by it. On a hit, set user_id to whatever
// names the feature hit (a hull, a cell, a surface); hop never reads it.
//
// get_bound may be read once, when the geometry is added: keep it fixed.
template <typename T> class simple_traceable {
public:
	virtual ~simple_traceable() = default;
	virtual void get_bound(aa_box<T> & result) = 0;
	// A point moving along seg: raycasts. seg.direction is never zero.
	virtual void trace_segment(simple_trace_hit<T> & result, const segment<T> & seg) = 0;
	// Mover c, its centre at seg.origin, moving along seg.direction. The direction may
	// be zero: then only whether c overlaps the geometry there.
	virtual void trace_solid(simple_trace_hit<T> & result, const rounded_box<T> & c, const segment<T> & seg) = 0;
};

} // namespace hop
