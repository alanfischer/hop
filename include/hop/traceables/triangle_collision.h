#pragma once

#include <algorithm>
#include <hop/force_inline.h>
#include <hop/hop.h>
#include <cstdint>
#include <type_traits>

// Per-triangle collision shared by the trimesh (BVH-fed) and heightfield (grid-fed)
// traceables. Each routine takes a triangle's corners and face normal directly, so
// where the candidate triangles come from is the caller's concern.
//
// Every mover is exact against a triangle:
//   - a capsule or sphere by the closest points of its spine (math/triangle.h);
//   - a box or convex solid through the configuration-space obstacle of the pair
//     (build_polytope_cso in collide.h): zero radius, plane-exact, so it stays
//     well conditioned in fixed point where GJK would not (see gjk_eligible_pair).
// Both run hop's conservative advancement, which owns the swept-contact semantics.

namespace hop::tri {

// Small distance below which two points are coincident (avoids dividing by a
// ~zero length when forming a contact normal). Per scalar type.
template <typename T> inline T contact_eps() {
	if constexpr (std::is_same_v<T, hop::fixed16>)
		return hop::fixed16::from_raw(16);
	else if constexpr (std::is_same_v<T, hop::fixed32>)
		return hop::fixed32::from_raw(int64_t(1) << 8);
	else
		return T(1e-6);
}

// Ray-triangle intersection (Möller–Trumbore). Returns the hit time in [0,1] (or
// 1 on miss); on hit fills `point` and `normal` (oriented against the ray).
template <typename T>
inline T ray_triangle(const hop::segment<T> & seg, const hop::vec3<T> & v0,
                      const hop::vec3<T> & v1, const hop::vec3<T> & v2,
                      const hop::vec3<T> & face_normal, hop::vec3<T> & point, hop::vec3<T> & normal,
                      T slack = T {}) {
	using tr = hop::scalar_traits<T>;
	const T zero {};
	hop::vec3<T> e1, e2;
	hop::sub(e1, v1, v0);
	hop::sub(e2, v2, v0);
	hop::vec3<T> h;
	hop::cross(h, seg.direction, e2);
	T a = hop::dot(e1, h);
	T eps;
	if constexpr (std::is_same_v<T, hop::fixed16>)
		eps = hop::fixed16::from_raw(1);
	else if constexpr (std::is_same_v<T, hop::fixed32>)
		eps = hop::fixed32::from_raw(1LL << 9); // ~1.2e-7, matching the float threshold
	else
		eps = T(1e-7);
	if (a > -eps && a < eps)
		return tr::one();
	// Edges and corners count as inside, with room for rounding: a ray along an edge shared by
	// two triangles (a heightfield's grid line, a trimesh's seam) is tested against only one
	// of them, and rounding could put it a hair outside that one. `slack`, a share of the
	// triangle's edges, is more room, for a caller whose coordinates are large beside them.
	T edge;
	if constexpr (std::is_same_v<T, hop::fixed16>)
		edge = hop::fixed16::from_raw(4);
	else if constexpr (std::is_same_v<T, hop::fixed32>)
		edge = hop::fixed32::from_raw(1LL << 12);
	else if constexpr (std::is_same_v<T, float>)
		edge = T(1e-5);
	else
		edge = T(1e-9);
	if (slack > edge)
		edge = slack;
	T inv_a = tr::one() / a;
	hop::vec3<T> s_vec;
	hop::sub(s_vec, seg.origin, v0);
	T u = hop::dot(s_vec, h) * inv_a;
	if (u < -edge || u > tr::one() + edge)
		return tr::one();
	hop::vec3<T> q;
	hop::cross(q, s_vec, e1);
	T v = hop::dot(seg.direction, q) * inv_a;
	if (v < -edge || (u + v) > tr::one() + edge)
		return tr::one();
	T time = hop::dot(e2, q) * inv_a;
	if (time < zero || time > tr::one())
		return tr::one();
	hop::mul(point, seg.direction, time);
	hop::add(point, seg.origin);
	normal = face_normal;
	if (hop::dot(normal, seg.direction) > zero)
		hop::neg(normal);
	return time;
}

// --- active edges ---
//
// Edge k of triangle (a, b, c) runs from corner k to corner k+1: a→b, b→c, c→a. Bit k
// of a triangle's `active` mask says whether that edge is a real feature a body can
// catch on. A seam between two coplanar triangles is not: an exact sweep would see its
// edge, and a box sliding over a flat mesh would stop at every seam. A contact on an
// inactive edge, or on a corner whose two edges are both inactive, takes the
// triangle's face normal instead (as Jolt's active edges do).

inline constexpr unsigned all_edges = 7;

// Edges bending more than this (sin 5°) are active.
template <typename T> inline T active_edge_sin() {
	return hop::scalar_traits<T>::from_milli(87);
}

// Edge p0→p1 of a triangle with normal `n`, against the neighbour across it, whose far
// corner is `q`. Measured from the front: a neighbour rising out of the triangle's
// plane is a concave crease, which the neighbour's own face takes, and one falling away
// by less than active_edge_sin rides over like a flat seam. Only a sharper convex edge
// is active (and, decided by the caller, an edge with no neighbour). Reads only
// positions, so a neighbour wound the other way counts the same.
template <typename T>
inline bool edge_is_active(const hop::vec3<T> & n, const hop::vec3<T> & p0, const hop::vec3<T> & p1,
                           const hop::vec3<T> & q) {
	hop::vec3<T> e, rel, across;
	hop::sub(e, p1, p0);
	hop::sub(rel, q, p0);
	const T drop = -hop::dot(n, rel);
	if (drop <= T {})
		return false;
	hop::cross(across, rel, e);
	// drop / distance from q to the edge's line > sin, without dividing.
	return drop * hop::length(e) > active_edge_sin<T>() * hop::length(across);
}

// Whether a contact along `n` (outward from the triangle) touches an inactive seam: the
// triangle's feature furthest along `n` is an inactive edge, or a corner whose two edges
// are both. The corners may be relative to any point.
template <typename T>
inline bool touches_seam(const hop::vec3<T> corner[3], const hop::vec3<T> & n, unsigned active) {
	using tr = hop::scalar_traits<T>;
	const T feature_tol = tr::from_milli(1);
	T d[3];
	for (int k = 0; k < 3; ++k)
		d[k] = hop::dot(n, corner[k]);
	const T top = tr::max_val(d[0], tr::max_val(d[1], d[2]));
	unsigned on = 0;
	for (int k = 0; k < 3; ++k)
		if (d[k] >= top - feature_tol)
			on |= 1u << k;
	if (on == all_edges)
		return false;  // all three corners: the face
	// The edges the feature lies on: one for an edge, two for a corner.
	unsigned edges = 0;
	for (int k = 0; k < 3; ++k)
		if ((on & ~((1u << k) | (1u << (k + 1) % 3))) == 0)
			edges |= 1u << k;
	return (edges & active) == 0;
}

// The face normal on the side of `x` (relative to the same point as `corner`).
template <typename T>
inline void face_side(hop::vec3<T> & n, const hop::vec3<T> corner[3], const hop::vec3<T> & face_n,
                      const hop::vec3<T> & x) {
	hop::vec3<T> rel;
	hop::sub(rel, x, corner[0]);
	if (hop::dot(face_n, rel) >= T {})
		n = face_n;
	else
		hop::neg(n, face_n);
}

// --- capsule (and sphere) vs triangle: closest points of the spine ---

// One-sided (FRONT face) static contact of a capsule spine (explicit endpoints p1,p2 +
// radius) with a triangle, all in the same frame. True when the spine is within
// radius + margin of the front face, with d its distance from the triangle, n the unit
// normal from the triangle toward it and ct the closest point on the triangle.
template <typename T>
HOP_FORCE_INLINE bool capsule_front_contact(const hop::vec3<T> & p1, const hop::vec3<T> & p2, T radius, T margin,
                                  const hop::vec3<T> & a, const hop::vec3<T> & b, const hop::vec3<T> & c,
                                  const hop::vec3<T> & face_n, unsigned active, T & d, hop::vec3<T> & n,
                                  hop::vec3<T> & ct) {
	using tr = hop::scalar_traits<T>;
	hop::vec3<T> cs;
	const T d2 = hop::closest_segment_triangle(p1, p2, a, b, c, cs, ct, contact_eps<T>());
	const T reach = radius + margin;
	if (d2 > reach * reach)
		return false;
	d = tr::sqrt(d2);
	// Normal from triangle toward the spine; degenerate when the spine pierces
	// the face (d≈0) — fall back to the stored face normal (keeps the push up).
	if (d > contact_eps<T>()) {
		hop::sub(n, cs, ct);
		hop::mul(n, tr::one() / d);
	} else {
		n = face_n;
	}
	// Front gate: reject the back-wound twin on mixed-winding BSP surfaces.
	if (hop::dot(face_n, n) < T {})
		return false;
	const hop::vec3<T> corner[3] = {a, b, c};
	if (touches_seam(corner, n, active))
		n = face_n;
	return true;
}

// Swept capsule-vs-triangle via the shared conservative-advancement loop with an
// analytic segment-vs-triangle closest-point. Distance-based (two-sided).
template <typename T>
inline hop::gjk_sweep_result<T> sweep_capsule_triangle(const hop::vec3<T> & p1_0, const hop::vec3<T> & p2_0,
                                                       const hop::vec3<T> & dir, T radius,
                                                       const hop::vec3<T> & a, const hop::vec3<T> & b,
                                                       const hop::vec3<T> & c, const hop::vec3<T> & face_n, T margin) {
	using tr = hop::scalar_traits<T>;
	hop::gjk_sweep_result<T> res;
	hop::conservative_advance<T>(res, dir, radius + margin, contact_eps<T>(),
	    [&](const hop::vec3<T> & xA, const hop::vec3<T> & /*seed*/,
	        T & dist, hop::vec3<T> & n, bool & deep) {
		    deep = false;
		    hop::vec3<T> p1, p2, cs, ct;
		    hop::add(p1, p1_0, xA);
		    hop::add(p2, p2_0, xA);
		    dist = tr::sqrt(hop::closest_segment_triangle(p1, p2, a, b, c, cs, ct, contact_eps<T>()));
		    if (dist > contact_eps<T>()) {
			    hop::sub(n, cs, ct);
			    hop::mul(n, tr::one() / dist);
		    } else {
			    n = face_n;
			    if (hop::dot(n, dir) > T {})
				    hop::neg(n);
		    }
	    });
	return res;
}

// A contact at the start that the motion does not head into: not a blocking hit for an
// exact trace (margin 0), which goes on to the next surface the motion meets, as
// trace_aa_box and plane_traceable do. The contact stays among the start touches. Moving
// away, the gap only grows (it is convex along the motion), so the triangle has no later
// hit. Speculative discovery (margin > 0) keeps reporting it.
template <typename T> inline bool leaves_start(T margin, T time, T approach, T tangential) {
	return margin == T {} && time == T {} && approach <= tangential;
}

// Whether the motion from `t` on never takes the spine more than `tol` into the
// triangle's real surface: a graze, as a ball rolling level off a crest touches the crest
// at its bottom and passes. The gap is convex along a straight motion, so a ternary
// search finds its least.
template <typename T>
inline bool spine_grazes(const hop::vec3<T> & p1, const hop::vec3<T> & p2, const hop::vec3<T> & dir, T radius,
                         const hop::vec3<T> & a, const hop::vec3<T> & b, const hop::vec3<T> & c, T t, T tol) {
	using tr = hop::scalar_traits<T>;
	auto gap = [&](T s) {
		hop::vec3<T> q1, q2, off, cs, ct;
		hop::mul(off, dir, s);
		hop::add(q1, p1, off);
		hop::add(q2, p2, off);
		return tr::sqrt(hop::closest_segment_triangle(q1, q2, a, b, c, cs, ct, contact_eps<T>())) - radius;
	};
	T lo = t, hi = tr::one();
	if (gap(hi) <= -tol)
		return false;
	const T len = hop::length(dir);
	const T third = tr::one() / tr::from_int(3);
	for (int i = 0; i < 40 && (hi - lo) * len > tol * tr::half(); ++i) {
		const T m1 = lo + (hi - lo) * third, m2 = hi - (hi - lo) * third;
		const T g1 = gap(m1), g2 = gap(m2);
		if (g1 <= -tol || g2 <= -tol)
			return false;
		if (g1 < g2)
			hi = m2;
		else
			lo = m1;
	}
	return true;
}

// --- trace queries ---

// A face the query culls, met from behind: a ray running along its normal, or a solid
// whose origin starts behind its plane. Meshes are two-sided; only a query narrows them.
template <typename T>
inline bool culls_ray(const hop::trace_query & query, const hop::vec3<T> & face_n, const hop::vec3<T> & dir) {
	return query.cull_back_faces && hop::dot(face_n, dir) > T {};
}

template <typename T>
inline bool culls_solid(const hop::trace_query & query, const hop::vec3<T> & face_n, const hop::vec3<T> & a,
                        const hop::vec3<T> & origin) {
	if (!query.cull_back_faces)
		return false;
	hop::vec3<T> rel;
	hop::sub(rel, origin, a);
	return hop::dot(face_n, rel) < T {};
}

// Runs one triangle's own test, which updates `result` (and `found`/`best_depth`) in place
// when the triangle takes the hit. A taken hit is tagged with `id`; one the query's veto
// rejects is undone, so the search goes on as if the triangle were absent. The veto is
// asked only about a triangle that took the hit.
template <typename T, typename Q, typename Test>
inline void query_triangle(const hop::trace_query & query, uintptr_t id, hop::collision<T, Q> & result,
                           bool & found, T & best_depth, Test && test) {
	const hop::collision<T, Q> before = result;
	const bool found_before = found;
	const T best_before = best_depth;
	test();
	const bool taken = found != found_before || best_depth != best_before || result.time != before.time ||
	                   result.depth != before.depth || result.point != before.point ||
	                   result.normal != before.normal;
	if (!taken)
		return;
	if (!query.accepts(id)) {
		result = before;
		found = found_before;
		best_depth = best_before;
		return;
	}
	result.user_id = id;
}

// --- the mover in the target's frame ---
//
// The query is carried into the target's local frame (where the geometry lives) and
// the result mapped back. A capsule or sphere is reduced to its spine there; a box or
// convex solid to a world_polytope.

// World-space capsule spine (p1,p2) + radius for the mover shape, honoring the
// mover solid's own orientation and the shape's local pose. A sphere collapses
// to a zero-length spine (p1==p2). Returns false for shapes with no spine.
template <typename T, typename Q>
inline bool mover_world_capsule(hop::solid<T, Q> * s, hop::shape<T, Q> * sh, const hop::vec3<T> & mover_pos,
                                hop::vec3<T> & p1, hop::vec3<T> & p2, T & radius) {
	hop::mat3<Q> Rm;
	world_rotation(Rm, s, sh);
	hop::vec3<T> base, off;
	hop::mul(base, s->get_orientation(), sh->get_local_position());
	hop::add(base, mover_pos);
	if (sh->get_type() == hop::shape_type::capsule) {
		const auto & cap = sh->get_capsule();
		hop::mul(off, Rm, cap.origin);
		hop::add(p1, base, off);
		hop::mul(off, Rm, cap.direction);
		hop::add(p2, p1, off);
		radius = cap.radius;
		return true;
	}
	if (sh->get_type() == hop::shape_type::sphere) {
		const auto & sph = sh->get_sphere();
		hop::mul(off, Rm, sph.origin);
		hop::add(p1, base, off);
		p2 = p1;
		radius = sph.radius;
		return true;
	}
	return false;
}

// Per-(spine, triangle) swept/recover, all expressed in the target's LOCAL
// frame: `p1`/`p2` are the local spine, `local_seg` the local mover segment
// (origin = mover position, direction = displacement). Results are written in
// local space; the caller maps them back to world by the target's rotation.
template <typename T, typename Q>
inline void capsule_local_vs_triangle(const hop::vec3<T> & p1, const hop::vec3<T> & p2, T radius,
                                      const hop::segment<T> & local_seg, bool is_static, T margin,
                                      const hop::vec3<T> & a, const hop::vec3<T> & b, const hop::vec3<T> & c,
                                      const hop::vec3<T> & face_n, unsigned active, hop::collision<T, Q> & result,
                                      bool & found, T & best_depth) {
	using tr = hop::scalar_traits<T>;
	if (is_static) {
		T d;
		hop::vec3<T> n, ct;
		if (capsule_front_contact(p1, p2, radius, margin, a, b, c, face_n, active, d, n, ct)) {
			T depth = radius - d;  // the push-out to the true (un-margined) surface
			if (depth < T {})
				depth = T {};
			if (!found || depth > best_depth) {
				best_depth = depth;
				result.time = T {};
				result.depth = depth;
				result.normal = n;
				result.point = local_seg.origin;
				found = true;
				result.impact = ct;
			}
		}
	} else {
		auto sweep = sweep_capsule_triangle(p1, p2, local_seg.direction, radius, a, b, c, face_n, margin);
		if (!sweep.hit || !(sweep.time < result.time || (sweep.time == result.time && sweep.depth > result.depth)))
			return;
		// The contact points at the time of impact.
		hop::vec3<T> p1t, p2t, cs, ct, off;
		hop::mul(off, local_seg.direction, sweep.time);
		hop::add(p1t, p1, off);
		hop::add(p2t, p2, off);
		hop::closest_segment_triangle(p1t, p2t, a, b, c, cs, ct, contact_eps<T>());
		const T tol = hop::ca_tolerance(contact_eps<T>());
		const hop::vec3<T> corner[3] = {a, b, c};
		const bool seam = touches_seam(corner, sweep.normal, active);
		if (seam)
			face_side(sweep.normal, corner, face_n, cs);
		const T approach = -hop::dot(local_seg.direction, sweep.normal);
		const T tangential = hop::length(local_seg.direction) * tr::from_milli(1);
		// Met at a seam: as on the polytope path, it blocks only a motion into the face.
		if (seam && sweep.depth <= tol && approach <= tangential)
			return;
		if (sweep.depth <= tol && spine_grazes(p1, p2, local_seg.direction, radius, a, b, c, sweep.time, tol))
			return;
		if (leaves_start(margin, sweep.time, approach, tangential))
			return;
		result.time = sweep.time;
		result.depth = sweep.depth;
		hop::mul(result.point, local_seg.direction, sweep.time);
		hop::add(result.point, local_seg.origin);
		result.normal = sweep.normal;
		result.impact = ct;
	}
}

// The contact a capsule spine (local p1..p2, radius) has with a triangle at the start:
// within radius + margin of its front, with the depth against that inflated surface
// (traceable.h). Fills `out` and returns true when there is one.
template <typename T, typename Q>
inline bool capsule_touch(const hop::vec3<T> & p1, const hop::vec3<T> & p2, T radius, T margin,
                          const hop::vec3<T> & origin, const hop::vec3<T> & a, const hop::vec3<T> & b,
                          const hop::vec3<T> & c, const hop::vec3<T> & face_n, unsigned active,
                          hop::collision<T, Q> & out) {
	T d;
	hop::vec3<T> n, ct;
	if (!capsule_front_contact(p1, p2, radius, margin, a, b, c, face_n, active, d, n, ct))
		return false;
	out.time = T {};
	out.depth = radius + margin - d;
	out.normal = n;
	out.point = origin;
	out.impact = ct;
	return true;
}

// A box or convex mover in the target's local frame, relative to the mover's origin
// there (local_seg.origin), plus a centre to measure contact points from.
template <typename T> struct local_polytope {
	hop::world_polytope<T> shape;
	hop::vec3<T> centre;          // relative, like the polytope
	hop::aa_box<T> bound;         // relative
};

// Per-thread scratch for the polytope path: clear() keeps capacity, so a warm tick
// allocates nothing.
template <typename T> struct polytope_scratch {
	local_polytope<T> mover;
	hop::world_polytope<T> triangle;
	hop::convex_solid<T> cso;
};

// Fills `out` for a box or convex shape; false for anything else. `Rt` takes world
// directions into the target's frame.
template <typename T, typename Q>
inline bool mover_local_polytope(local_polytope<T> & out, hop::solid<T, Q> * s, hop::shape<T, Q> * sh,
                                 const hop::mat3<Q> & Rt) {
	using tr = hop::scalar_traits<T>;
	const auto type = sh->get_type();
	if (type != hop::shape_type::box && type != hop::shape_type::convex_solid)
		return false;
	hop::mat3<Q> Rm, R;
	world_rotation(Rm, s, sh);
	hop::mul(R, Rt, Rm);
	hop::vec3<T> world_base, base;
	hop::mul(world_base, s->get_orientation(), sh->get_local_position());
	hop::mul(base, Rt, world_base);
	hop::build_world_polytope(out.shape, sh, R, base);
	if (out.shape.empty())
		return false;
	if (out.shape.is_box) {
		hop::rotate_aabb(out.bound, sh->get_box(), R);
		hop::add(out.bound, base);
		out.centre = out.shape.center;
		return true;
	}
	const auto & v = out.shape.verts;
	out.bound.mins = out.bound.maxs = v[0];
	hop::vec3<T> sum;
	for (const auto & p : v) {
		out.bound.merge(p);
		hop::add(sum, p);
	}
	hop::div(out.centre, sum, tr::from_int(static_cast<int>(v.size())));
	return true;
}

// Per-(polytope, triangle) swept/recover in the target's local frame, for the mover
// in `scratch.mover`. Writes local results like capsule_local_vs_triangle. `active` is
// the triangle's active-edge mask. `touch`, when given, receives the contact the mover
// has at the start (time 0) or keeps time 1 for none: the same CSO answers both. For
// `ground`, see trace_solid_triangles.
template <typename T, typename Q>
inline void polytope_local_vs_triangle(polytope_scratch<T> & scratch, const hop::segment<T> & local_seg,
                                       bool is_static, T margin, const hop::vec3<T> & a, const hop::vec3<T> & b,
                                       const hop::vec3<T> & c, const hop::vec3<T> & face_n, unsigned active,
                                       hop::collision<T, Q> & result, bool & found, T & best_depth,
                                       bool ground, hop::collision<T, Q> * touch = nullptr) {
	using tr = hop::scalar_traits<T>;
	const local_polytope<T> & mover = scratch.mover;
	const hop::vec3<T> & o = local_seg.origin;
	hop::vec3<T> corner[3];
	hop::sub(corner[0], a, o);
	hop::sub(corner[1], b, o);
	hop::sub(corner[2], c, o);
	const T h = hop::dot(face_n, corner[0]);
	const T tol = hop::ca_tolerance(contact_eps<T>());

	// The triangle's own plane is one of the CSO's. If it separates the mover over the
	// whole motion (beyond the contact tolerance for a sweep), nothing else can touch,
	// and most of a mesh's candidates go here without building a CSO.
	{
		T along, against;
		mover.shape.support_pair(face_n, along, against);
		const T reach = is_static ? T {} : tol;
		const T moved = hop::dot(face_n, local_seg.direction);
		const T above = -against - h - margin;  // the gap in front of the face, at the start
		const T below = h - along - margin;     // the gap behind it
		if (above > reach && above + moved > reach)
			return;
		if (below > reach && below - moved > reach)
			return;
	}

	hop::convex_solid<T> & cso = scratch.cso;
	hop::build_triangle_polytope(scratch.triangle, corner[0], corner[1], corner[2], face_n, contact_eps<T>());
	// Face planes first, as trace_pair_oriented_polytope builds them: the CSO's distance
	// is the largest over its planes, so one face plane that keeps the config point
	// clear over the whole motion (at the start, for a static test, where any gap is a
	// miss; past conservative advancement's tolerance at both ends of a sweep, and so all
	// along it) proves the miss the full set would find. The edge × edge planes are
	// most of a build's work, and most builds that get past the triangle's own plane
	// still miss.
	hop::build_polytope_cso(cso, mover.shape, scratch.triangle, contact_eps<T>(), true);
	{
		const T clear = tol + tol;
		for (const auto & p : cso.planes) {
			const T d = p.distance + margin;
			if (is_static ? -d > T {} : (-d > clear && hop::dot(p.normal, local_seg.direction) - d > clear))
				return;
		}
	}
	hop::add_cso_edge_planes(cso, mover.shape, scratch.triangle, contact_eps<T>());

	// Ground the mover is in at the start, behind every plane, has no way out of its back.
	auto & planes = cso.planes;
	const bool up_only = ground && std::all_of(planes.begin(), planes.end(), [](const auto & p) { return p.distance >= T {}; });
	if (up_only)
		planes.erase(std::remove_if(planes.begin(), planes.end(),
		                            [&](const auto & p) { return hop::dot(p.normal, face_n) < T {}; }),
		             planes.end());

	// The normal a contact reports. Distances and times always come from the CSO, so a
	// contact exists only where the mover truly touches the triangle. If what it
	// touches is an inactive edge, or a corner on two of them, the contact takes the
	// face's normal, on the side the mover's centre is. True when it did.
	auto on_seam = [&](const hop::vec3<T> & x, hop::vec3<T> & n) {
		if (!touches_seam(corner, n, active))
			return false;
		if (up_only) {
			n = face_n;
		} else {
			hop::vec3<T> centre;
			hop::add(centre, mover.centre, x);
			face_side(n, corner, face_n, centre);
		}
		return true;
	};

	// The contact point: the point of the triangle nearest the mover's centre at `x`.
	auto impact_at = [&](const hop::vec3<T> & x, hop::vec3<T> & out) {
		hop::vec3<T> centre;
		hop::add(centre, mover.centre, x);
		hop::add(centre, o);
		hop::closest_point_triangle(out, centre, a, b, c);
	};

	// The contact at the start, against the inflated CSO: what a zero-length segment
	// reports.
	auto start_contact = [&](hop::collision<T, Q> & out) {
		T dist;
		const int bi = hop::cso_signed_distance(cso, hop::vec3<T>(), dist);
		if (dist > T {})
			return false;
		hop::vec3<T> n = cso.planes[bi].normal;
		on_seam(hop::vec3<T>(), n);
		out.time = T {};
		out.depth = -dist;
		out.normal = n;
		out.point = o;
		impact_at(hop::vec3<T>(), out.impact);
		return true;
	};

	if (is_static) {
		if (margin > T {})
			for (auto & p : cso.planes)
				p.distance = p.distance + margin;
		hop::collision<T, Q> here;
		if (!start_contact(here))
			return;
		if (touch)
			*touch = here;
		if (found && here.depth <= best_depth)
			return;
		best_depth = here.depth;
		found = true;
		result.time = here.time;
		result.depth = here.depth;
		result.normal = here.normal;
		result.point = here.point;
		result.impact = here.impact;
		return;
	}

	hop::gjk_sweep_result<T> res;
	hop::sweep_cso(res, cso, local_seg.direction, margin, contact_eps<T>());
	if (touch)
		start_contact(*touch);
	if (!res.valid || !res.hit)
		return;
	hop::vec3<T> x;
	hop::mul(x, local_seg.direction, res.time);
	const T tangential = hop::length(local_seg.direction) * tr::from_milli(1);
	if (res.depth <= tol) {
		// A graze: met where two of the obstacle's planes meet, running along one of
		// them. A box sliding level off a ledge touches the ledge's edge with its side
		// and its bottom at once, and along its bottom it can never get more than the
		// tolerance into the real surface (the planes carry the margin). Not a block,
		// however the other plane faces.
		for (const auto & p : cso.planes) {
			if (hop::dot(p.normal, x) - p.distance > -(tol + margin) &&
			    -hop::dot(local_seg.direction, p.normal) <= tangential)
				return;
		}
	}
	if (on_seam(x, res.normal)) {
		// Met at a seam. Unless the mover is already in past the contact tolerance, it
		// blocks only if the motion runs into the face: sliding along a flat mesh it
		// does not, and the seam is not there.
		const T approach = -hop::dot(local_seg.direction, res.normal);
		if (res.depth <= tol && approach <= tangential)
			return;
	}
	if (leaves_start(margin, res.time, -hop::dot(local_seg.direction, res.normal), tangential))
		return;
	if (!(res.time < result.time || (res.time == result.time && res.depth > result.depth)))
		return;
	result.time = res.time;
	result.depth = res.depth;
	result.normal = res.normal;
	hop::add(result.point, o, x);
	impact_at(x, result.impact);
}

// AABB enclosing the capsule spine p1..p2 grown by `radius`.
template <typename T>
inline void spine_aabb(hop::aa_box<T> & box, const hop::vec3<T> & p1,
                       const hop::vec3<T> & p2, T radius) {
	box.mins = p1;
	box.maxs = p1;
	box.merge(p2);
	grow(box, radius);
}

// A traceable's solid trace, shared by the trimesh (BVH) and heightfield (grid)
// traceables: transform the world query into the target's local frame by Rᵀ, reduce
// each mover shape there, run it against each candidate triangle, and map the contacts
// back to world by R. The only per-traceable difference, how candidate triangles are
// found, is the `enumerate` callback: it receives the local query AABB and a visitor
// `visit(a, b, c, face_n, id, active)` to call for each candidate triangle the query's
// bits meet (in local space; `id` is the triangle's user_id, `active` its active-edge
// mask). Facing and the veto are applied here.
//
// Fills out[0..count) in world space with traceable::trace_solid's contract: the
// blocking hit, then the surfaces touched at the start, one per normal, the deepest of
// each. With no blocking hit, the deepest of those comes first.
//
// `ground` says the triangles are the top of something solid, all facing out of it. A box
// or convex shape that is in one is then pushed out of its front, however little of it is
// left there. The shortest way out of a thin one is as often the back, and lying across a
// ridge it would be pushed up by one triangle and down by the next, until it was through.
// (Spheres and capsules are only ever pushed out of a front.)
template <typename T, typename Q, typename Enumerate>
inline int trace_solid_triangles(hop::collision<T, Q> out[], int max_out, hop::solid<T, Q> * s,
                                 const hop::vec3<T> & position, const hop::mat3<Q> & orientation,
                                 const hop::segment<T> & seg, T margin, const hop::trace_query & query,
                                 bool ground, Enumerate && enumerate) {
	using tr = hop::scalar_traits<T>;
	if (max_out < 1)
		return 0;
	hop::mat3<Q> Rt;
	hop::transpose(Rt, orientation);
	hop::segment<T> local_seg;
	hop::vec3<T> rel;
	hop::sub(rel, seg.origin, position);
	hop::mul(local_seg.origin, Rt, rel);
	hop::mul(local_seg.direction, Rt, seg.direction);

	const bool is_static = (hop::dot(seg.direction, seg.direction) == T {});
	hop::collision<T, Q> local;
	bool found = false;
	T best_depth = T {};

	// The surfaces touched at the start, in local space: one per normal, the deepest.
	const T same_surface = tr::from_milli(950);
	const int keep = max_out - 1 < hop::contact_list<T, Q>::capacity ? max_out - 1 : hop::contact_list<T, Q>::capacity;
	hop::collision<T, Q> touches[hop::contact_list<T, Q>::capacity];
	int ntouch = 0;
	auto add_touch = [&](const hop::collision<T, Q> & t) {
		int shallowest = -1;
		for (int k = 0; k < ntouch; ++k) {
			if (hop::dot(touches[k].normal, t.normal) > same_surface) {
				if (t.depth > touches[k].depth)
					touches[k] = t;
				return;
			}
			if (shallowest < 0 || touches[k].depth < touches[shallowest].depth)
				shallowest = k;
		}
		if (ntouch < keep)
			touches[ntouch++] = t;
		else if (shallowest >= 0 && t.depth > touches[shallowest].depth)
			touches[shallowest] = t;
	};

	HOP_THREAD_LOCAL polytope_scratch<T> scratch;
	for (const auto & sh_ptr : s->get_shapes()) {
		hop::shape<T, Q> * sh = sh_ptr.get();
		// The shape in the local frame, and the box around it at the start.
		hop::vec3<T> p1w, p2w, p1, p2;
		T radius {};
		hop::aa_box<T> q;
		const bool spine = mover_world_capsule(s, sh, seg.origin, p1w, p2w, radius);
		if (spine) {
			hop::vec3<T> t;
			hop::sub(t, p1w, position); hop::mul(p1, Rt, t);
			hop::sub(t, p2w, position); hop::mul(p2, Rt, t);
			spine_aabb(q, p1, p2, radius);
		} else if (mover_local_polytope(scratch.mover, s, sh, Rt)) {
			q = scratch.mover.bound + local_seg.origin;
		} else {
			continue;  // a traceable mover has no sweep against a mesh
		}
		if (!is_static)
			q.merge(q + local_seg.direction);

		enumerate(q, [&](const hop::vec3<T> & a, const hop::vec3<T> & b, const hop::vec3<T> & c,
		                 const hop::vec3<T> & face_n, uintptr_t id, unsigned active) {
			if (culls_solid(query, face_n, a, local_seg.origin))
				return;
			hop::collision<T, Q> touch;
			touch.time = tr::one();
			query_triangle(query, id, local, found, best_depth, [&] {
				if (spine)
					capsule_local_vs_triangle(p1, p2, radius, local_seg, is_static, margin,
					    a, b, c, face_n, active, local, found, best_depth);
				else
					polytope_local_vs_triangle(scratch, local_seg, is_static, margin, a, b, c, face_n, active,
					    local, found, best_depth, ground, keep > 0 ? &touch : nullptr);
			});
			if (keep <= 0)
				return;
			if (spine && !capsule_touch(p1, p2, radius, margin, local_seg.origin, a, b, c, face_n, active, touch))
				return;
			if (touch.time == T {} && query.accepts(id)) {
				touch.user_id = id;
				add_touch(touch);
			}
		});
	}

	auto to_world = [&](hop::collision<T, Q> & w, const hop::collision<T, Q> & l) {
		w.reset();
		w.time = l.time;
		w.depth = l.depth;
		hop::mul(w.normal, orientation, l.normal);
		hop::vec3<T> wp;
		hop::mul(wp, orientation, l.point);
		hop::add(w.point, wp, position);
		hop::mul(wp, orientation, l.impact);
		hop::add(w.impact, wp, position);
		w.user_id = l.user_id;
	};

	int n = 0;
	int first = -1;  // the touch standing in for a missing blocking hit
	if (found || local.time < tr::one()) {
		to_world(out[n++], local);
	} else {
		for (int k = 0; k < ntouch; ++k)
			if (first < 0 || touches[k].depth > touches[first].depth)
				first = k;
		if (first >= 0)
			to_world(out[n++], touches[first]);
	}
	for (int k = 0; k < ntouch && n < max_out; ++k) {
		if (k == first)
			continue;
		if (first < 0 && n > 0 && hop::dot(touches[k].normal, local.normal) > same_surface)
			continue;  // the blocking hit's own surface
		to_world(out[n++], touches[k]);
	}
	return n;
}

} // namespace hop::tri
