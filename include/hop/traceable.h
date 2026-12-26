#pragma once

#include <hop/collision.h>
#include <hop/math/mat3.h>
#include <hop/math/segment.h>
#include <hop/trace_query.h>

namespace hop {

// Interface for custom collision geometry that a solid can be swept against.
//
// Implementors must handle BOTH swept and static-overlap queries:
//
//   trace_segment — raycasting; `seg.direction` is always non-zero.
//
//   trace_solid   — solid-vs-traceable swept test.  `seg.origin` is the
//                   solid's starting position; `seg.direction` is its
//                   displacement for this frame.
//
//                   IMPORTANT: `seg.direction` may be zero (static overlap /
//                   point-in-shape query).  The built-in shape testers (sphere,
//                   capsule, aa_box) all handle zero direction via a dedicated
//                   test_inside path and return t=0 when the solid is already
//                   overlapping.  Traceable implementations must do the same —
//                   a direction-based denom guard (e.g. `if denom >= 0: skip`)
//                   will silently discard every triangle when direction is zero,
//                   making the overlap test always report "clear".
//
//                   Recommended pattern: check `dot(dir, dir) == T{}` at the
//                   top of trace_solid and run a static Minkowski-sum overlap
//                   check (see tri::trace_solid_triangles in
//                   triangle_collision.h, which trimesh_traceable and
//                   heightfield_traceable delegate to).
//
//                   When returning t=0 (overlap), also set `result.depth` to
//                   the penetration depth — the distance the solid must move
//                   along `result.normal` to reach the surface.  The simulator
//                   uses this for position correction.  Leaving it at 0 falls
//                   back to an epsilon nudge, which is safe but slower to
//                   resolve deep penetrations.
//
//                   `margin` (0 = exact surface) Minkowski-inflates the
//                   geometry outward by that distance, so a solid whose surface
//                   is within `margin` of the mesh registers as an overlap (t=0)
//                   even when not actually penetrating.  This is how the
//                   speculative-contacts pipeline discovers near-resting
//                   contacts against a mesh.  Report `result.depth` measured
//                   against the *inflated* surface (depth = margin - true_gap);
//                   the simulator recovers the true signed gap as
//                   (margin - depth).  Swept hits (t > 0) should likewise stop
//                   at the inflated surface.  Treat margin == 0 as the exact
//                   mesh; sweep_slide bodies and public queries pass it.
//
//                   CONTACT POINT: on a hit, set `result.impact` to the world
//                   contact point ON THE TRACEABLE's surface (not the mover).
//                   `result.point` is the mover's origin at impact; `result.impact`
//                   is the witness point on the mesh/plane, which lever-arm math
//                   (kinematic angular carry, angular impulse response) needs as
//                   `r = impact - solid_position`.  collide.h does not fabricate
//                   one for traceables, so a trace that leaves impact unset
//                   reports the origin (0,0,0).  The built-in
//                   traceables fill it; see trimesh_traceable / plane_traceable.
//
// QUERY (both calls): `query` says which of the traceable's features this trace
// meets. A feature it rejects is absent: skip it and keep searching, so the next
// nearest one can win, which is why the filter runs here and not after the trace.
// The static-overlap and margin paths honour it too, or a filtered feature would
// still push a body out. Test `meets()` and `cull_back_faces` before the
// intersection, and call `accepts()` only for a feature that would beat the best
// hit so far. The simulator has already tested collide_with_bits against the owning
// solid, so a traceable that isn't divided into features may ignore the query.
//
// SEVERAL SURFACES (trace_solid): out[0] is the blocking hit, the one a single-result
// trace would give: the earliest time, or among overlaps the deepest. out[1..] are the
// other surfaces the body touches at the START of the segment: overlaps, and contacts
// within `margin`, each reported as a static overlap (time 0, depth against the
// inflated surface) with its own normal and user_id. One entry per surface: merge
// coplanar features (a floor made of many triangles is one surface), keeping the
// deepest. max_out == 1 asks for the blocking hit alone. Return 0 for no hit; a
// returned entry needs no initialising by the caller.
//
// An exact trace (margin 0) that starts inside a surface and moves out of it, or along
// it, is not blocked by it: out[0] is the next surface the motion meets, and the one it
// leaves is among out[1..]. With nothing ahead, the deepest start contact is out[0], or
// for max_out == 1 there is no hit, as for a box or plane the body moves out of. A
// margin trace (speculative discovery) reports every start contact as a blocking hit.
//
// The simulator builds a contact for each surface, so a body in a corner holds the
// floor and both walls. Report only out[0] and a crowd presses it through the
// surfaces nobody reported.
//
// FEATURE ID: on a hit, set `result.user_id` to whatever names the feature hit (a
// triangle index, a cell, a pointer). It is the value `query.accepts` is asked
// about; hop never reads it.
template <typename T, typename Q> class traceable {
public:
	virtual ~traceable() = default;
	virtual void get_bound(aa_box<T> & result) = 0;
	// `orientation` is the traceable's world rotation (solid_orientation ·
	// shape_local_rotation). The geometry is authored in the traceable's local
	// frame; implementors transform the query into that frame with its transpose
	// and map results back. Identity (the common case) is an exact no-op.
	virtual void trace_segment(collision<T, Q> & result, const vec3<T> & position, const mat3<Q> & orientation, const segment<T> & seg,
	                           const trace_query & query) = 0;
	// Fills out[0..count) and returns count, at most max_out; see SEVERAL SURFACES.
	virtual int trace_solid(collision<T, Q> out[], int max_out, solid<T, Q> * s, const vec3<T> & position,
	                        const mat3<Q> & orientation, const segment<T> & seg, T margin,
	                        const trace_query & query) = 0;
};

} // namespace hop
