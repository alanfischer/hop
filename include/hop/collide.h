#pragma once

#include <hop/force_inline.h>
#include <hop/collision.h>
#include <hop/math/bounding.h>
#include <hop/math/gjk.h>
#include <hop/math/intersect.h>
#include <hop/math/project.h>
#include <hop/math/support.h>
#include <hop/scalar_traits.h>
#include <hop/shape.h>
#include <hop/solid.h>

// Reusable swept-collision routines. Pure functions of geometry + epsilon —
// they hold no state, so they can be called outside the simulator (e.g. from
// editor tooling, query layers, or alternate broad phases). The simulator
// composes these with its spatial collection and manager hooks.
//
// What lives here:
//   - Shape-vs-segment primitives: trace_aa_box / sphere / capsule / convex.
//   - Rounded×polytope sweeps (trace_pair_gjk): analytic closest points for a
//     box or a convex face, GJK for a convex's edges and vertices.
//   - Oriented polytope×polytope sweeps through a configuration-space obstacle
//     (build_polytope_cso, sweep_cso, trace_pair_oriented_polytope).
//   - Contact manifolds: clipping a resting pair into up to max_manifold_points
//     points (manifold_for_solids and helpers).
//   - Solid-pair dispatchers: test_segment / test_solid pick the right
//     primitive for each shape pair and fold per-shape hits into `result`.
//
// merge_collision is the simulator-level fold used between solids (it
// respects an average_normals flag, unlike the unconditional intra-solid
// averaging inside test_segment/test_solid).

namespace hop {

template <typename T, typename Q>
void trace_aa_box(collision<T, Q> & c, const segment<T> & seg, const aa_box<T> & box) {
	if (test_inside(box, seg.origin)) {
		T dix = scalar_traits<T>::abs(seg.origin.x - box.mins.x);
		T diy = scalar_traits<T>::abs(seg.origin.y - box.mins.y);
		T diz = scalar_traits<T>::abs(seg.origin.z - box.mins.z);
		T dax = scalar_traits<T>::abs(seg.origin.x - box.maxs.x);
		T day = scalar_traits<T>::abs(seg.origin.y - box.maxs.y);
		T daz = scalar_traits<T>::abs(seg.origin.z - box.maxs.z);

		auto neg_x = constants<T>::neg_x_unit_vec3();
		auto neg_y = constants<T>::neg_y_unit_vec3();
		auto neg_z = constants<T>::neg_z_unit_vec3();
		auto pos_x = constants<T>::x_unit_vec3();
		auto pos_y = constants<T>::y_unit_vec3();
		auto pos_z = constants<T>::z_unit_vec3();

		vec3<T> face_normal;
		T depth = diz;
		face_normal.set(neg_z);
		if (daz < depth) { depth = daz; face_normal.set(pos_z); }
		if (dix < depth) { depth = dix; face_normal.set(neg_x); }
		if (dax < depth) { depth = dax; face_normal.set(pos_x); }
		if (diy < depth) { depth = diy; face_normal.set(neg_y); }
		if (day < depth) { depth = day; face_normal.set(pos_y); }

		// An overlapping mover that is already heading OUT through the face nearest it
		// is not reported. This looks like an inconsistency next to convex_solid, which
		// reports regardless, and it is load-bearing: test_solid reaches here for the
		// box-vs-box pair (via the Minkowski sum below), so a body separating from a
		// surface it overlaps would otherwise be handed to the solver as
		// penetration-at-frame-start and pushed along the contact normal while it was
		// already leaving. Without it, riders in a rotating cockpit wedge into its walls
		// and are lifted.
		//
		// A ZERO-length segment (a point query) skips the test and is always reported.
		// Set before the guard below: the flag says the segment BEGAN here, which is true
		// whichever way it is now heading. After the guard it would mean "began here and I
		// chose to report it", which is not what collision::started_inside documents and
		// would silently mislead a caller using it as a containment test.
		c.started_inside = true;

		if (!is_zero(seg.direction) && dot(seg.direction, face_normal) >= T {})
			return;

		c.time = T {};
		c.depth = depth;
		c.normal.set(face_normal);
		c.point.set(seg.origin);
	} else {
		c.time = find_intersection(seg, box, c.point, c.normal);
	}
}

// `exact` is the exact swept query (sweep_slide, public trace_solid): a mover that
// starts touching is blocked only if it heads INTO the sphere, as in trace_aa_box.
// Margin-shell discovery (speculative) passes false and keeps reporting a contact the
// mover is not leaving by more than epsilon — that is what discovering it means.
template <typename T, typename Q>
void trace_sphere(collision<T, Q> & c, const segment<T> & seg, const sphere<T> & sph, T epsilon, bool exact = false) {
	using tr = scalar_traits<T>;
	if (test_inside(sph, seg.origin)) {
		vec3<T> n;
		n.set(seg.origin);
		sub(n, sph.origin);
		T dist = length(n);
		if (!normalize_carefully(n, epsilon)) {
			// Origin exactly at sphere center — use negative direction as normal
			normalize(n, seg.direction);
			neg(n);
		}
		c.started_inside = true;   // began here either way -- see trace_aa_box
		// Separating movers are not reported -- see trace_aa_box. A zero-length segment
		// has dot() == 0 and so still reports, which is what a point query needs. For an
		// exact sweep a tangent slide (dot == 0) passes too: `<= epsilon` blocked it, so
		// a sphere/capsule touching a neighbour re-traced the same t=0 hit until
		// max_collision_iterations and never moved.
		const T d = dot(n, seg.direction);
		const bool blocked = exact ? (is_zero(seg.direction) || d < T {}) : d <= epsilon;
		if (blocked) {
			c.time = T {};
			c.depth = sph.radius - dist;
			c.point.set(seg.origin);
			c.normal.set(n);
		} else {
			c.time = tr::one();
		}
	} else {
		c.time = find_intersection(seg, sph, c.point, c.normal);
	}
}

template <typename T, typename Q>
void trace_capsule(collision<T, Q> & c, const segment<T> & seg, const capsule<T> & cap, T epsilon, bool exact = false) {
	vec3<T> p1, p2;
	segment<T> s;
	s.origin.set(cap.origin);
	s.direction.set(cap.direction);
	project(p1, p2, s, seg, epsilon);
	sphere<T> sph;
	sph.set(p1, cap.radius);
	trace_sphere(c, seg, sph, epsilon, exact);
}

template <typename T, typename Q>
void trace_capsule_capsule(collision<T, Q> & c,
                           const segment<T> & seg,
                           const vec3<T> & base,
                           const vec3<T> & D1,
                           const vec3<T> & D2,
                           T radius,
                           T epsilon,
                           bool exact = false) {
	using tr = scalar_traits<T>;
	const T one = tr::one();
	T zero_val {};

	// The Minkowski sum of two capsule spines forms a parallelogram with vertices:
	//   V0 = base,  V1 = base + D2,  V2 = base + D2 - D1,  V3 = base - D1
	// inflated by the combined radius.
	//
	// We trace the 4 edges as capsules, plus an analytical interior-interior solve
	// for when both closest-point parameters are in (0,1).

	c.time = one;

	capsule<T> edge_cap;
	collision<T, Q> edge_col;
	auto trace_edge = [&](const vec3<T> & origin, const vec3<T> & dir) {
		edge_cap.set(origin, dir, radius);
		edge_col.reset();
		trace_capsule(edge_col, seg, edge_cap, epsilon, exact);
		if (edge_col.time < c.time) {
			c.time = edge_col.time;
			c.point.set(edge_col.point);
			c.normal.set(edge_col.normal);
			if (exact) {
				// Carry the overlap depth too, or an overlapping capsule pair reports
				// depth 0 and update_solid never pushes it apart.
				c.depth = edge_col.depth;
				c.started_inside = c.started_inside || edge_col.started_inside;
			}
		}
	};

	vec3<T> v3;
	sub(v3, base, D1);
	vec3<T> v1;
	add(v1, base, D2);
	vec3<T> neg_D1;
	neg(neg_D1, D1);

	// V0->V1 = capsule(base, D2, R) — sh1-start vs sh2-spine
	trace_edge(base, D2);
	// V3->V2 = capsule(base - D1, D2, R) — sh1-end vs sh2-spine
	trace_edge(v3, D2);
	// V0->V3 = capsule(base, -D1, R) — sh2-start vs sh1-spine
	trace_edge(base, neg_D1);
	// V1->V2 = capsule(base + D2, -D1, R) — sh2-end vs sh1-spine
	trace_edge(v1, neg_D1);

	// Between the ends of both, the two are closest along the spines' common perpendicular
	// n, so what's left is a slab: the moving point (relative to base) is |n·G| from the
	// parallelogram's plane, which shrinks linearly in t, and meets it where the nearest
	// points of both spines lie within them. Linear, so neither a slow mover nor fixed
	// point loses it to a squared motion.
	vec3<T> u1(D1), u2(D2), n;
	const T l1 = length(D1), l2 = length(D2);
	if (!normalize_carefully(u1, epsilon) || !normalize_carefully(u2, epsilon))
		return; // one is a sphere: the edges were all of it
	const T d12 = dot(u1, u2);
	const T den = one - d12 * d12; // sin² of the angle between them
	cross(n, u1, u2);
	if (den <= epsilon || !normalize_carefully(n, epsilon))
		return; // (nearly) parallel: the edges cover it
	vec3<T> G;
	sub(G, seg.origin, base);
	T h = dot(G, n);
	T closing = -dot(seg.direction, n);
	if (h < zero_val || (h == zero_val && closing < zero_val)) { // n from the other spine to this; if they meet, back the way it came
		neg(n);
		h = -h;
		closing = -closing;
	}
	// Are the nearest points of the two spines, with the mover at G, within both?
	auto between_ends = [&](const vec3<T> & at) {
		const T g1 = dot(at, u1), g2 = dot(at, u2);
		const T s = d12 * g2 - g1, u = g2 - d12 * g1; // along each, times den
		return s > zero_val && s < l1 * den && u > zero_val && u < l2 * den;
	};
	if (h < radius) {
		// Crossed already. The perpendicular is the shortest way apart, so this answers as
		// trace_sphere does for a start inside, in place of whatever an edge said.
		if (!between_ends(G))
			return;
		const bool blocked = exact ? (is_zero(seg.direction) || closing > zero_val) : closing >= -epsilon;
		c.started_inside = true;
		c.time = blocked ? zero_val : one;
		c.depth = blocked ? radius - h : zero_val;
		if (blocked) {
			c.point.set(seg.origin);
			c.normal.set(n);
		}
		return;
	}
	const T gap = h - radius;
	if (gap >= closing) // (so the division's quotient is under one)
		return;
	const T t_hit = gap / closing;
	if (t_hit >= c.time)
		return;
	vec3<T> travel;
	mul(travel, seg.direction, t_hit);
	add(G, travel);
	if (!between_ends(G))
		return;
	c.time = t_hit;
	add(c.point, seg.origin, travel);
	c.normal.set(n);
}

template <typename T, typename Q>
void trace_convex_solid(collision<T, Q> & c, const segment<T> & seg, const convex_solid<T> & cs, T epsilon) {
	using tr = scalar_traits<T>;
	const T one = tr::one();
	T zero_val {};
	T half_epsilon = epsilon * tr::half();
	c.time = one;

	// Check if segment origin is inside the convex solid (all planes)
	bool inside = true;
	T closest_dist = -tr::default_max_position_component();
	int closest_plane = -1;
	for (int i = 0; i < static_cast<int>(cs.planes.size()); ++i) {
		T d = dot(cs.planes[i].normal, seg.origin) - cs.planes[i].distance;
		if (d > -half_epsilon) {
			inside = false;
			break;
		}
		if (d > closest_dist) {
			closest_dist = d;
			closest_plane = i;
		}
	}
	if (inside && closest_plane >= 0) {
		c.time = zero_val;
		c.depth = -closest_dist;
		c.point.set(seg.origin);
		c.normal.set(cs.planes[closest_plane].normal);
		c.started_inside = true;
		return;
	}

	for (int i = 0; i < static_cast<int>(cs.planes.size()); ++i) {
		T denom = dot(cs.planes[i].normal, seg.direction);
		if (denom >= zero_val)
			continue; // Only accept entry planes (segment moving into plane)
		T t = (cs.planes[i].distance - dot(cs.planes[i].normal, seg.origin)) / denom;
		if (t >= zero_val && t <= one) {
			vec3<T> u;
			mul(u, seg.direction, t);
			add(u, seg.origin);

			bool b = true;
			for (int j = 0; j < static_cast<int>(cs.planes.size()); ++j) {
				if (i == j)
					continue;
				if (dot(cs.planes[j].normal, u) - cs.planes[j].distance > zero_val) {
					b = false;
					break;
				}
			}
			if (b && t < c.time) {
				c.time = t;
				c.point.set(u);
				c.normal.set(cs.planes[i].normal);
			}
		}
	}
}

// Build the exact Minkowski sum convex ⊕ (box centered at origin with
// half-extents `box_half`) into `out`. The sum has two families of faces:
// each of the convex's N faces, inflated by the box's support along that
// normal (= |n.x|*h.x + |n.y|*h.y + |n.z|*h.z); and the 6 axis-aligned box
// faces, each at distance `sup(convex, axis) + box_half[axis]`. Omitting
// the second family leaves the polytope unbounded along axis directions,
// producing false-positive static overlaps that freeze the swept trace.
template <typename T>
void build_convex_box_minkowski(convex_solid<T> & out,
                                const convex_solid<T> & convex,
                                const vec3<T> & box_half) {
	const aa_box<T> box(-box_half.x, -box_half.y, -box_half.z, box_half.x, box_half.y, box_half.z);
	out.vertices.clear();
	out.planes = convex.planes;
	out.planes.reserve(convex.planes.size() + 6);
	vec3<T> sup;
	for (auto & p : out.planes) {
		support(sup, box, p.normal);
		p.distance = p.distance + dot(sup, p.normal);
	}
	const vec3<T> axes[6] = {
		constants<T>::x_unit_vec3(),     constants<T>::neg_x_unit_vec3(),
		constants<T>::y_unit_vec3(),     constants<T>::neg_y_unit_vec3(),
		constants<T>::z_unit_vec3(),     constants<T>::neg_z_unit_vec3(),
	};
	const T half_along[6] = { box_half.x, box_half.x, box_half.y, box_half.y, box_half.z, box_half.z };
	for (int i = 0; i < 6; ++i) {
		support(sup, convex, axes[i]);
		out.planes.push_back(plane<T>(axes[i], dot(sup, axes[i]) + half_along[i]));
	}
}

// The configuration-space obstacle b ⊕ (−a) into `out`: b's faces pushed out by a's
// support against each normal, then a's faces, negated, pushed out by b's.
template <typename T>
void build_convex_convex_minkowski(convex_solid<T> & out, const convex_solid<T> & a, const convex_solid<T> & b) {
	out.vertices.clear();
	out.planes = b.planes;
	out.planes.reserve(b.planes.size() + a.planes.size());
	vec3<T> sup;
	vec3<T> neg_n;
	for (auto & p : out.planes) {
		neg(neg_n, p.normal);
		support(sup, a, neg_n);
		p.distance = p.distance + dot(sup, neg_n);
	}
	for (const auto & p1 : a.planes) {
		neg(neg_n, p1.normal);
		support(sup, b, neg_n);
		out.planes.push_back(plane<T>(neg_n, p1.distance + dot(sup, neg_n)));
	}
}

// Dispatch helpers for test_solid's convex-vs-* branches. `inflated_cs` is
// the target-side convex solid with its planes already inflated by the
// Minkowski-sum amount for the opposing shape (scalar radius, or per-plane
// `support(shape, p.normal)` for convex-vs-convex). Both helpers normalize
// col.point to s1's center at impact.
//
// Forward: sh1 is primitive, sh2 is convex. sh1_offset is sh1's reference
// point in s1's local frame (already includes lp1).
template <typename T, typename Q>
void trace_forward_convex(collision<T, Q> & col,
                          const segment<T> & seg,
                          const vec3<T> & s2_position,
                          const vec3<T> & lp2,
                          const convex_solid<T> & inflated_cs,
                          const vec3<T> & sh1_offset,
                          T epsilon) {
	using tr = scalar_traits<T>;
	segment<T> tmp;
	tmp.set(seg);
	sub(tmp.origin, s2_position);
	sub(tmp.origin, lp2);
	add(tmp.origin, sh1_offset);
	trace_convex_solid(col, tmp, inflated_cs, epsilon);
	if (col.time < tr::one()) {
		vec3<T> travel;
		mul(travel, seg.direction, col.time);
		add(col.point, seg.origin, travel);
	}
}

// Inverted: sh1 is convex, sh2 is primitive. Traces sh2's reference point
// backwards against sh1's convex. sh2_offset is sh2's reference point in
// s2's local frame (does NOT include lp_delta — helper adds it).
template <typename T, typename Q>
void trace_inverted_convex(collision<T, Q> & col,
                           const segment<T> & seg,
                           const vec3<T> & s1_position,
                           const vec3<T> & s2_position,
                           const vec3<T> & lp_delta,
                           const convex_solid<T> & inflated_cs,
                           const vec3<T> & sh2_offset,
                           T epsilon) {
	using tr = scalar_traits<T>;
	segment<T> tmp;
	mul(tmp.direction, seg.direction, -tr::one());
	tmp.origin.set(s2_position);
	sub(tmp.origin, s1_position);
	add(tmp.origin, lp_delta);
	add(tmp.origin, sh2_offset);
	collision<T, Q> icol;
	trace_convex_solid(icol, tmp, inflated_cs, epsilon);
	if (icol.time < tr::one()) {
		col.time = icol.time;
		col.depth = icol.depth;
		col.normal.set(icol.normal);
		neg(col.normal);
		vec3<T> travel;
		mul(travel, seg.direction, icol.time);
		add(col.point, seg.origin, travel);
	}
}

// Build a convex_solid in WORLD orientation for the rounded×convex inflation
// fallback: each plane's normal is rotated by Rc (= the convex's world rotation),
// its distance left unchanged (a pure rotation about the shape's local origin
// preserves dot(n, x)), then inflated by the primitive's rounded radius, the
// margin, and — for a capsule — the per-plane support of its spine direction
// max(0, -nw·D_world). Handing the resulting world-oriented planes to the
// translate-only trace_forward/inverted_convex is what lets the fallback respect
// an oriented convex. Identity Rc is plain local-plane inflation, exactly.
template <typename T, typename Q>
inline void inflate_convex_world(convex_solid<T> & out, const convex_solid<T> & in,
                                 const mat3<Q> & Rc, T radius, bool is_capsule,
                                 const vec3<T> & D_world, T margin) {
	using tr = scalar_traits<T>;
	out.vertices.clear();
	out.planes.resize(in.planes.size());
	for (size_t i = 0; i < in.planes.size(); ++i) {
		vec3<T> nw;
		mul(nw, Rc, in.planes[i].normal);
		T d = in.planes[i].distance + radius + margin;
		// The reference point is the spine's start and the spine runs on along D, so the
		// start can sit as far as the spine's length behind a face the end touches:
		// the configuration-space obstacle reaches out by max(0, -n·D), not +n·D.
		if (is_capsule)
			d = d + tr::max_val(T {}, -dot(nw, D_world));
		out.planes[i].normal.set(nw);
		out.planes[i].distance = d;
	}
}

// Six-plane convex view of an aa_box, in the box's own frame. Outward normals with
// `n·x <= distance` inside, matching what inflate_convex_world expects. Vertices are
// left empty: that routine consumes planes only.
template <typename T>
inline void convex_from_box(convex_solid<T> & out, const aa_box<T> & b) {
	using tr = scalar_traits<T>;
	const T p = tr::one();
	const T n = -tr::one();
	const T z = T {};
	out.vertices.clear();
	out.planes.resize(6);
	out.planes[0].normal.set(p, z, z);  out.planes[0].distance =  b.maxs.x;
	out.planes[1].normal.set(n, z, z);  out.planes[1].distance = -b.mins.x;
	out.planes[2].normal.set(z, p, z);  out.planes[2].distance =  b.maxs.y;
	out.planes[3].normal.set(z, n, z);  out.planes[3].distance = -b.mins.y;
	out.planes[4].normal.set(z, z, p);  out.planes[4].distance =  b.maxs.z;
	out.planes[5].normal.set(z, z, n);  out.planes[5].distance = -b.mins.z;
}

// The polytope geometry of a box-or-convex shape. A box is materialised into the
// caller's scratch (six planes); a convex_solid is returned as-is. Lets the rounded
// backstops below serve both, so a rotated box and a rotated convex get the same
// orientation-aware treatment.
template <typename T, typename Q>
inline const convex_solid<T> & polytope_of(const shape<T, Q> * sh, convex_solid<T> & scratch) {
	if (sh->get_type() == shape_type::box) {
		convex_from_box(scratch, sh->get_box());
		return scratch;
	}
	return sh->get_convex_solid();
}

// Orientation-aware plane-inflation fallback for a rounded primitive (sphere or
// capsule) sweeping against a polytope (convex_solid or box) — GJK's deep-penetration /
// cheap-narrowphase backstop (GJK itself already handles orientation). Forward:
// the primitive is the mover (s1); inverted: the convex is the mover (s1). Both
// rotate the convex into world orientation (inflate_convex_world) and place every
// reference point through the solids' orientations, mirroring trace_pair_gjk's
// placement (Ri = solid_orientation · shape_local_rotation; base = solid_position
// + solid_orientation · local_position). Under identity orientations this is
// translation alone, bit for bit.
template <typename T, typename Q>
void trace_rounded_convex_forward(collision<T, Q> & col, const segment<T> & seg,
                                  solid<T, Q> * s1, solid<T, Q> * s2, shape<T, Q> * sh1, shape<T, Q> * sh2,
                                  const vec3<T> & lp1, const vec3<T> & lp2, T margin, T epsilon) {
	const bool is_capsule = sh1->get_type() == shape_type::capsule;
	const T radius = is_capsule ? sh1->get_capsule().radius : sh1->get_sphere().radius;
	const vec3<T> & prim_origin = is_capsule ? sh1->get_capsule().origin : sh1->get_sphere().origin;
	mat3<Q> Rc, R1;
	world_rotation(Rc, s2, sh2);
	world_rotation(R1, s1, sh1);
	vec3<T> D_world;
	if (is_capsule)
		mul(D_world, R1, sh1->get_capsule().direction);
	HOP_THREAD_LOCAL convex_solid<T> cs, box_scratch;
	inflate_convex_world(cs, polytope_of(sh2, box_scratch), Rc, radius, is_capsule, D_world, margin);
	// Primitive reference offset from s1's position: s1_orientation·lp1 + R1·prim_origin.
	vec3<T> sh1_offset, ro;
	mul(sh1_offset, s1->get_orientation(), lp1);
	mul(ro, R1, prim_origin);
	add(sh1_offset, ro);
	// Convex shape origin offset from s2's position: s2_orientation·lp2.
	vec3<T> lp2w;
	mul(lp2w, s2->get_orientation(), lp2);
	trace_forward_convex(col, seg, s2->get_position(), lp2w, cs, sh1_offset, epsilon);
}

template <typename T, typename Q>
void trace_rounded_convex_inverted(collision<T, Q> & col, const segment<T> & seg,
                                   solid<T, Q> * s1, solid<T, Q> * s2, shape<T, Q> * sh1, shape<T, Q> * sh2,
                                   const vec3<T> & lp1, const vec3<T> & lp2, T margin, T epsilon) {
	const bool is_capsule = sh2->get_type() == shape_type::capsule;
	const T radius = is_capsule ? sh2->get_capsule().radius : sh2->get_sphere().radius;
	const vec3<T> & prim_origin = is_capsule ? sh2->get_capsule().origin : sh2->get_sphere().origin;
	mat3<Q> Rc, R2;
	world_rotation(Rc, s1, sh1);
	world_rotation(R2, s2, sh2);
	vec3<T> D_world;
	if (is_capsule)
		mul(D_world, R2, sh2->get_capsule().direction);
	HOP_THREAD_LOCAL convex_solid<T> cs, box_scratch;
	inflate_convex_world(cs, polytope_of(sh1, box_scratch), Rc, radius, is_capsule, D_world, margin);
	// lp_delta in world: s2_orientation·lp2 − s1_orientation·lp1 (trace_inverted_convex
	// adds it to s2_position − s1_position to reach the convex's local frame).
	vec3<T> lp_delta_w, t;
	mul(lp_delta_w, s2->get_orientation(), lp2);
	mul(t, s1->get_orientation(), lp1);
	sub(lp_delta_w, t);
	// Primitive reference within its own shape rotation: R2·prim_origin.
	vec3<T> sh2_offset;
	mul(sh2_offset, R2, prim_origin);
	trace_inverted_convex(col, seg, s1->get_position(), s2->get_position(), lp_delta_w, cs, sh2_offset, epsilon);
}

// Do two capsules, one of a's (with a at `at`) and one of b's, cross between their ends? For an
// overlap test beside test_solid, which misses that when nothing moves: it finds the ends, and
// where a move meets the middle. Along unit directions, so that a fixed8's products fit
// (project's of two segments don't, past a few metres).
template <typename T, typename Q>
bool capsules_cross(const solid<T, Q> * a, const vec3<T> & at, const solid<T, Q> * b, T epsilon) {
	using tr = scalar_traits<T>;
	// A capsule's spine in the world: from `o`, the length returned along the unit `u`.
	auto spine = [&](vec3<T> & o, vec3<T> & u, const solid<T, Q> * s, const vec3<T> & position, const shape<T, Q> * sh) {
		mat3<Q> R;
		world_rotation(R, s, sh);
		vec3<T> origin;
		mul(origin, R, sh->get_capsule().origin);
		mul(o, s->get_orientation(), sh->get_local_position());
		add(o, position);
		add(o, origin);
		mul(u, R, sh->get_capsule().direction);
		const T len = length(u);
		if (len > epsilon)
			div(u, len);
		return len;
	};
	for (auto & sa : a->get_shapes()) {
		if (sa->get_type() != shape_type::capsule)
			continue;
		for (auto & sb : b->get_shapes()) {
			if (sb->get_type() != shape_type::capsule)
				continue;
			vec3<T> oa, ua, ob, ub, w;
			const T la = spine(oa, ua, a, at, sa.get()), lb = spine(ob, ub, b, b->get_position(), sb.get());
			const T d = dot(ua, ub), den = tr::one() - d * d;
			if (la <= epsilon || lb <= epsilon || den <= epsilon)
				continue; // a sphere, or parallel: the ends decide
			sub(w, oa, ob);
			const T wa = dot(w, ua), wb = dot(w, ub);
			const T s = (d * wb - wa) / den, t = (wb - d * wa) / den; // where they are closest
			if (s < T {} || s > la || t < T {} || t > lb)
				continue;
			mul(ua, s);
			mul(ub, t);
			add(w, ua);
			sub(w, ub);
			if (length(w) <= sa->get_capsule().radius + sb->get_capsule().radius)
				return true;
		}
	}
	return false;
}

// World contact point on a ROUNDED shape's surface, along `n` from its centre.
// `n` points from this shape's solid toward the partner, so centre + n*radius is the
// point that touches. A capsule contributes whichever end of its segment lies further
// along n. Needed because the polytope side cannot answer this — see the caller.
template <typename T, typename Q>
inline void rounded_contact_point(const solid<T, Q> * s, const shape<T, Q> * sh, const vec3<T> & lp,
                                  const vec3<T> & n, vec3<T> & out) {
	mat3<Q> R;
	world_rotation(R, s, sh);
	vec3<T> local_ref;
	T radius;
	if (sh->get_type() == shape_type::capsule) {
		const auto & c = sh->get_capsule();
		radius = c.radius;
		vec3<T> end;
		add(end, c.origin, c.direction);
		// Rotate both candidates into the solid frame before comparing against n.
		vec3<T> a_w, b_w;
		mul(a_w, R, c.origin);
		mul(b_w, R, end);
		local_ref = (dot(b_w, n) > dot(a_w, n)) ? b_w : a_w;
	} else {
		radius = sh->get_sphere().radius;
		mul(local_ref, R, sh->get_sphere().origin);
	}
	// centre = solid position + orientation*local_position + R*primitive origin
	vec3<T> centre;
	mul(centre, s->get_orientation(), lp);
	add(centre, s->get_position());
	add(centre, local_ref);
	vec3<T> off;
	mul(off, n, radius);
	add(out, centre, off);
}

// Core (radius-excluded) support point of a primitive shape in its OWN local
// frame. Sphere/capsule contribute only their skeleton (point/segment); their
// radius is added back as conservative_advance's combined_radius. Shape-type dispatch that
// keeps math/gjk.h shape-agnostic.
template <typename T, typename Q>
inline void gjk_local_support(vec3<T> & out, const shape<T, Q> * sh, const vec3<T> & dir) {
	switch (sh->get_type()) {
		case shape_type::box:
			support(out, sh->get_box(), dir);
			break;
		case shape_type::sphere:
			out = sh->get_sphere().origin;
			break;
		case shape_type::capsule: {
			const auto & c = sh->get_capsule();
			vec3<T> end;
			add(end, c.origin, c.direction);
			out = (dot(end, dir) > dot(c.origin, dir)) ? end : c.origin;
			break;
		}
		case shape_type::convex_solid:
			support(out, sh->get_convex_solid(), dir);
			break;
		default:
			out.reset();
			break;
	}
}

// World support, axis-aligned (no rotation): base = solid_position + local_position.
template <typename T, typename Q>
inline void gjk_core_support(vec3<T> & out, const shape<T, Q> * sh, const vec3<T> & base, const vec3<T> & dir) {
	gjk_local_support(out, sh, dir);
	add(out, base);
}

// World support, oriented by R (with Rt = Rᵀ precomputed): the shape is rotated
// about its local origin then placed at base, so support_world(d) =
// R·support_local(Rᵀ·d) + base. Used when a solid and/or shape carries a static
// rotation; the result is in world space, so GJK runs unchanged and its normal
// comes out world-space too (no post-rotation needed).
template <typename T, typename Q>
inline void gjk_core_support(vec3<T> & out, const shape<T, Q> * sh, const mat3<Q> & R, const mat3<Q> & Rt,
                             const vec3<T> & base, const vec3<T> & dir) {
	vec3<T> ld, ls;
	mul(ld, Rt, dir);
	gjk_local_support(ls, sh, ld);
	mul(out, R, ls);
	add(out, base);
}

template <typename T, typename Q>
inline T gjk_core_radius(const shape<T, Q> * sh) {
	switch (sh->get_type()) {
		case shape_type::sphere:
			return sh->get_sphere().radius;
		case shape_type::capsule:
			return sh->get_capsule().radius;
		default:
			return T {};
	}
}

inline bool is_rounded_shape(shape_type t) { return t == shape_type::sphere || t == shape_type::capsule; }
inline bool is_polytope_shape(shape_type t) { return t == shape_type::box || t == shape_type::convex_solid; }

// The pairs the GJK path owns: exactly one side rounded (sphere/capsule), the
// other a polytope (box/convex). Rounded×rounded keeps its exact analytic
// solver (trace_sphere/capsule); polytope×polytope keeps the cheap inflation
// path (zero combined radius would make GJK resolve contact at dist≈0, which
// loses precision in fixed-point). The non-zero rounded radius is what keeps GJK
// well-conditioned, so it is the defining property of eligibility — not a paste
// pattern across branches.
inline bool gjk_eligible_pair(shape_type a, shape_type b) {
	return (is_rounded_shape(a) && is_polytope_shape(b)) || (is_polytope_shape(a) && is_rounded_shape(b));
}

// Analytic core closest point between a rounded shape (sphere center / capsule
// spine) and an oriented box, in the form conservative_advance's closest functor
// wants: `dist` is the core separation, `n` the unit axis outward from the box
// toward the rounded shape, `deep` set when the rounded core reaches inside the box.
//
// These are the fixed-point-robust replacement for GJK on the rounded×box pairs.
// GJK reconstructs the (small) closest vector as v = Σ wᵢ·yᵢ, a weighted average of
// the box's far vertices; for a large box that is a small difference of large terms,
// and fixed16 loses it to cancellation — the sweep then misses the resting contact
// and the shape tunnels (see math/gjk.h). Clamping/projecting onto the box and
// subtracting computes that small vector directly, exact at any box size.

// Transform a world point into the box's local frame.
template <typename T, typename Q>
inline void box_to_local(vec3<T> & out, const vec3<T> & p, const vec3<T> & box_base,
                         const mat3<Q> & RboxT, bool identity) {
	if (identity) {
		sub(out, p, box_base);
	} else {
		vec3<T> d;
		sub(d, p, box_base);
		mul(out, RboxT, d);
	}
}

// Clamp a box-local point into the box; returns true when it was already inside
// (no axis clamped) — genuine core penetration, with no usable separating axis.
template <typename T>
inline bool box_clamp_local(const aa_box<T> & box, const vec3<T> & pl, vec3<T> & cl) {
	using tr = scalar_traits<T>;
	cl.x = tr::clamp(box.mins.x, box.maxs.x, pl.x);
	cl.y = tr::clamp(box.mins.y, box.maxs.y, pl.y);
	cl.z = tr::clamp(box.mins.z, box.maxs.z, pl.z);
	return cl.x == pl.x && cl.y == pl.y && cl.z == pl.z;
}

// Turn a box-local closest pair (pl on the rounded core, cl on the box) into the
// distance and the world-space outward (box→core) unit normal.
template <typename T, typename Q>
inline void box_local_result(const vec3<T> & pl, const vec3<T> & cl, const mat3<Q> & Rbox,
                             bool identity, T & dist, vec3<T> & n, T epsilon) {
	vec3<T> diff_l;
	sub(diff_l, pl, cl); // box surface -> rounded core, box-local
	vec3<T> diff;
	if (identity)
		diff.set(diff_l);
	else
		mul(diff, Rbox, diff_l);
	dist = length(diff);
	n.set(diff);
	normalize_carefully(n, epsilon);
}

// Sphere case: closest point on the box to the sphere center.
template <typename T, typename Q>
inline void box_point_core_closest(const vec3<T> & center, const vec3<T> & box_base,
                                   const mat3<Q> & Rbox, const mat3<Q> & RboxT,
                                   const aa_box<T> & box, bool identity,
                                   T & dist, vec3<T> & n, bool & deep, T epsilon) {
	vec3<T> pl;
	box_to_local(pl, center, box_base, RboxT, identity);
	vec3<T> cl;
	deep = box_clamp_local(box, pl, cl);
	if (deep) {
		dist = T {};
		n.reset();
		return;
	}
	box_local_result(pl, cl, Rbox, identity, dist, n, epsilon);
}

// Slope of the squared spine-to-box distance at the spine end l, looking along dir·d;
// false when that end is in the box.
template <typename T>
inline bool box_segment_end_slope(const vec3<T> & l, const vec3<T> & d, const aa_box<T> & box, bool forward,
                                  T & num) {
	num = T {};
	bool outside = false;
	for (int a = 0; a < 3; ++a) {
		const T step = forward ? d[a] : -d[a];
		T g;
		if (l[a] < box.mins[a] || (l[a] == box.mins[a] && step < T {}))
			g = l[a] - box.mins[a];
		else if (l[a] > box.maxs[a] || (l[a] == box.maxs[a] && step > T {}))
			g = l[a] - box.maxs[a];
		else
			continue;
		outside = true;
		num += d[a] * g;
	}
	return outside;
}

// Capsule case: closest point between the spine and the box. The squared distance is
// convex and piecewise quadratic between face-plane cuts, so the first piece whose
// minimum comes before its end holds it.
template <typename T, typename Q>
inline void box_segment_core_closest(const vec3<T> & p0, const vec3<T> & p1, const vec3<T> & box_base,
                                     const mat3<Q> & Rbox, const mat3<Q> & RboxT,
                                     const aa_box<T> & box, bool identity,
                                     T & dist, vec3<T> & n, bool & deep, T epsilon) {
	using tr = scalar_traits<T>;
	vec3<T> l0, l1;
	box_to_local(l0, p0, box_base, RboxT, identity);
	box_to_local(l1, p1, box_base, RboxT, identity);
	vec3<T> d;
	sub(d, l1, l0); // spine direction, box-local
	T t, slope;
	// A resting capsule is nearly always closest at an end.
	if (box_segment_end_slope(l0, d, box, true, slope) && slope >= T {}) {
		t = T {};
	} else if (box_segment_end_slope(l1, d, box, false, slope) && slope <= T {}) {
		t = tr::one();
	} else {
		// Only a plane the ends straddle cuts the spine, which keeps |s0| < |d| and the
		// quotient in range for fixed point.
		T cuts[8];
		int nc = 0;
		cuts[nc++] = T {};
		for (int a = 0; a < 3; ++a) {
			const T planes[2] = {box.mins[a], box.maxs[a]};
			for (const T plane : planes) {
				const T s0 = plane - l0[a], s1 = plane - l1[a];
				if ((s0 < T {}) != (s1 < T {})) {
					const T c = s0 / d[a];
					int k = nc++;
					for (; cuts[k - 1] > c; --k)
						cuts[k] = cuts[k - 1];
					cuts[k] = c;
				}
			}
		}
		cuts[nc++] = tr::one();
		t = tr::one();
		for (int i = 0; i + 1 < nc; ++i) {
			const T ta = cuts[i], tb = cuts[i + 1];
			const T tm = (ta + tb) * tr::half();
			// Over one piece each axis stays below, above or within the box: f = Σ (g + t·d)².
			T num {}, den {};
			for (int a = 0; a < 3; ++a) {
				const T x = l0[a] + d[a] * tm;
				T g;
				if (x < box.mins[a])
					g = l0[a] - box.mins[a];
				else if (x > box.maxs[a])
					g = l0[a] - box.maxs[a];
				else
					continue;
				num += d[a] * g;
				den += d[a] * d[a];
			}
			if (num == T {} && den == T {}) {
				t = tm; // flat: the spine runs through the box, or alongside it
				break;
			}
			if (-num < tb * den) {
				t = -num <= ta * den ? ta : -num / den;
				break;
			}
		}
	}
	vec3<T> pl, cl;
	mul(pl, d, t);
	add(pl, l0);
	deep = box_clamp_local(box, pl, cl);
	if (deep) {
		dist = T {};
		n.reset();
		return;
	}
	box_local_result(pl, cl, Rbox, identity, dist, n, epsilon);
}

// Rounded core against a convex_solid's face planes, in the convex's local frame: a
// sphere's centre (l1 == l0) or a capsule's spine l0→l1. GJK rebuilds the small contact
// vector from the polytope's far vertices, which fixed16 loses to cancellation on a big
// convex; a plane's signed distance is one dot product, exact at any size.
//
// Each plane i bounds the distance from below by the least s_i = n_i·x − d_i along the
// spine (at an end, s_i being linear), and the largest such bound m is the best. Its
// face settles the query when the stretch of spine whose projection lands on the face
// comes within epsilon of m: m <= distance <= s_i there. Report m, which errs toward
// stopping short, and the face normal. Edges, vertices, touching and overlap return
// false for GJK to decide.
template <typename T>
inline bool convex_face_core_closest(const convex_solid<T> & cs, const vec3<T> & l0, const vec3<T> & l1,
                                     T & dist, int & face, T epsilon) {
	using tr = scalar_traits<T>;
	const T zero {};
	const bool point = l0.x == l1.x && l0.y == l1.y && l0.z == l1.z; // a sphere: one end
	const int np = static_cast<int>(cs.planes.size());
	int best = -1;
	T bm {}, b0 {}, b1 {};
	for (int i = 0; i < np; ++i) {
		const plane<T> & pl = cs.planes[i];
		const T s0 = dot(pl.normal, l0) - pl.distance;
		const T s1 = point ? s0 : dot(pl.normal, l1) - pl.distance;
		const T m = tr::min_val(s0, s1);
		if (best < 0 || m > bm) {
			best = i;
			bm = m;
			b0 = s0;
			b1 = s1;
		}
	}
	if (best < 0 || bm <= zero)
		return false;
	const vec3<T> & ni = cs.planes[best].normal;
	// The spine's span [ta, tb] whose projection onto plane i stays inside every other
	// plane (within epsilon): each such test is linear in t, so it cuts an interval.
	T ta = zero, tb = tr::one();
	for (int j = 0; j < np; ++j) {
		if (j == best)
			continue;
		const plane<T> & pl = cs.planes[j];
		const T c = dot(pl.normal, ni);
		const T g0 = dot(pl.normal, l0) - pl.distance - b0 * c;
		const T g1 = point ? g0 : dot(pl.normal, l1) - pl.distance - b1 * c;
		const bool in0 = g0 <= epsilon, in1 = g1 <= epsilon;
		if (!in0 && !in1)
			return false;
		if (in0 != in1) {
			const T t = (epsilon - g0) / (g1 - g0); // straddles, so in [0, 1]: no overflow
			if (in0)
				tb = tr::min_val(tb, t);
			else
				ta = tr::max_val(ta, t);
			if (ta > tb)
				return false;
		}
	}
	// The lowest point of that span over plane i, against the bound.
	const T t = b1 < b0 ? tb : ta;
	if (b0 + (b1 - b0) * t - bm > epsilon)
		return false;
	dist = bm;
	face = best;
	return true;
}

// A shape's world rotation, solid orientation · local rotation, into R; returns
// whether it is a real rotation. The cached flags settle the common unturned case
// without touching R (leave it identity); a product of two rotations can still come
// out identity, so that case is checked too.
template <typename T, typename Q> inline bool shape_world_rotation(mat3<Q> & R, const solid<T, Q> * s, const shape<T, Q> * sh) {
	if (!s->is_oriented() && !sh->is_rotated())
		return false;
	world_rotation(R, s, sh);
	return R != mat3<Q>();
}

// Fill col from a conservative-advancement sweep: on a hit its time, normal and depth,
// with col.point at s1's reference position then; otherwise a miss (time one).
template <typename T, typename Q>
HOP_FORCE_INLINE void fill_from_sweep(collision<T, Q> & col, const segment<T> & seg, const gjk_sweep_result<T> & res, bool hit) {
	if (hit) {
		col.time = res.time;
		col.normal.set(res.normal);
		col.depth = res.depth;
		vec3<T> travel;
		mul(travel, seg.direction, res.time);
		add(col.point, seg.origin, travel);
	} else {
		col.time = scalar_traits<T>::one();
	}
}

// Swept trace for a rounded-shape (sphere / capsule) vs polytope (box or convex_solid)
// pair: conservative advancement on the closest points of the two cores, which gives
// true edge/vertex contact normals (a capsule rides up a thin ledge instead of hitting
// a fabricated vertical wall). A box's closest point is analytic everywhere; a
// convex's is analytic on a face and GJK on its edges and vertices (see below). A=s1
// sweeps by seg.direction; B=s2 is static. Fills `col` (col.point is s1's reference
// position at impact, matching the rest of test_solid) and returns true. Returns false
// on deep core penetration, so the caller falls back to the plane-inflation / AABB
// path for recovery; the `use_gjk` flag on test_solid forces that path globally.
template <typename T, typename Q>
inline bool trace_pair_gjk(collision<T, Q> & col, const segment<T> & seg,
                                  solid<T, Q> * s1, solid<T, Q> * s2, shape<T, Q> * sh1, shape<T, Q> * sh2,
                                  const vec3<T> & lp1, const vec3<T> & lp2,
                                  T margin, T epsilon, bool discovery = false) {
	using tr = scalar_traits<T>;
	// Each shape's world rotation = solid_orientation · shape_local_rotation; its
	// world origin = solid_position + solid_orientation · local_position. (For
	// identity orientations this is exactly translation alone.)
	mat3<Q> Ra, Rb; // identity unless a rotation is in play
	const bool rot_a = shape_world_rotation(Ra, s1, sh1);
	const bool rot_b = shape_world_rotation(Rb, s2, sh2);
	vec3<T> base_a, base_b, off;
	if (s1->is_oriented()) {
		mul(off, s1->get_orientation(), lp1);
		add(base_a, seg.origin, off);
	} else {
		add(base_a, seg.origin, lp1);
	}
	if (s2->is_oriented()) {
		mul(off, s2->get_orientation(), lp2);
		add(base_b, s2->get_position(), off);
	} else {
		add(base_b, s2->get_position(), lp2);
	}

	T combined_radius = gjk_core_radius(sh1) + gjk_core_radius(sh2) + margin;
	gjk_sweep_result<T> res;

	// Rounded (sphere/capsule) × box or convex_solid: an analytic closest point instead of
	// GJK, whose reconstruction of the (small) contact vector from the polytope's far
	// vertices loses it to fixed-point cancellation on a big polytope. A box's is exact
	// everywhere (box_*_core_closest); a convex's face planes are exact when a face holds
	// the contact (convex_face_core_closest), and GJK keeps its edges and vertices. So a
	// sphere/capsule resting on or sliding across a big top keeps its contact under
	// fixed16. conservative_advance still owns the swept semantics — only the
	// closest-point method changes.
	// The caller only dispatches gjk_eligible_pair() pairs, so exactly one side is a
	// polytope (box/convex) and the other rounded: the polytope is either the target
	// or the mover.
	const bool poly_is_target = is_polytope_shape(sh2->get_type());
	const bool poly_is_mover = !poly_is_target;
	// Roles: the mover is shape A (swept by xA); the polytope may be the mover or the
	// target. The analytic closest points return the axis outward from the polytope
	// toward the rounded core, so when the polytope is the mover we negate it
	// (conservative_advance wants outward from B(target) toward A).
	shape<T, Q> * rsh = poly_is_target ? sh1 : sh2;
	const shape<T, Q> * psh = poly_is_target ? sh2 : sh1;
	const bool is_box = psh->get_type() == shape_type::box;
	const mat3<Q> & Rp = poly_is_target ? Rb : Ra;
	const mat3<Q> & Rr = poly_is_target ? Ra : Rb;
	const vec3<T> & poly_base0 = poly_is_target ? base_b : base_a; // polytope origin, pre-sweep
	const vec3<T> & rnd_base0 = poly_is_target ? base_a : base_b; // rounded origin, pre-sweep
	const bool poly_id = !(poly_is_target ? rot_b : rot_a);
	const bool rnd_id = !(poly_is_target ? rot_a : rot_b);
	mat3<Q> RpT;
	if (!poly_id)
		transpose(RpT, Rp);
	// Rounded core endpoints in the rounded shape's local frame (e1 == e0 for a
	// sphere), rotated into world orientation ONCE here — they are invariant across
	// the conservative_advance iterations, so the lambda only adds the (moving) base.
	const bool is_capsule = rsh->get_type() == shape_type::capsule;
	vec3<T> e0, e1;
	if (is_capsule) {
		e0.set(rsh->get_capsule().origin);
		add(e1, e0, rsh->get_capsule().direction);
	} else {
		e0.set(rsh->get_sphere().origin);
		e1.set(e0);
	}
	vec3<T> re0, re1; // world-oriented offsets of the endpoints from the rounded base
	if (rnd_id) {
		re0.set(e0);
		re1.set(e1);
	} else {
		mul(re0, Rr, e0);
		mul(re1, Rr, e1);
	}
	// One conservative_advance per polytope type, so each compiles to its own tight
	// loop. `closest` gets the core's world endpoints and the polytope's base at this
	// step, and returns whether its normal is the analytic one, outward from the
	// polytope (to be negated when the polytope is the mover) rather than GJK's.
	auto advance = [&](auto && closest) {
		conservative_advance<T>(res, seg.direction, combined_radius, epsilon,
		    [&](const vec3<T> & xA, const vec3<T> & seed, T & dist, vec3<T> & n, bool & deep) {
			    // Only the mover (shape A) gets the sweep offset.
			    vec3<T> rnd_base(rnd_base0), pbase(poly_base0);
			    if (poly_is_target)
				    add(rnd_base, xA);
			    else
				    add(pbase, xA);
			    vec3<T> p0, p1; // rounded core endpoints in world
			    add(p0, rnd_base, re0);
			    add(p1, rnd_base, re1);
			    if (closest(p0, p1, pbase, xA, seed, dist, n, deep) && poly_is_mover)
				    neg(n);
		    }, discovery);
	};
	if (is_box) {
		const aa_box<T> & box = psh->get_box();
		advance([&](const vec3<T> & p0, const vec3<T> & p1, const vec3<T> & pbase, const vec3<T> &,
		            const vec3<T> &, T & dist, vec3<T> & n, bool & deep) {
			if (is_capsule)
				box_segment_core_closest(p0, p1, pbase, Rp, RpT, box, poly_id, dist, n, deep, epsilon);
			else
				box_point_core_closest(p0, pbase, Rp, RpT, box, poly_id, dist, n, deep, epsilon);
			return true;
		});
	} else {
		const convex_solid<T> & cs = psh->get_convex_solid();
		// Early out for a clearly separated pair, as the oriented polytope path does
		// against its CSO: a face plane's distance bounds the core's distance to the
		// convex from below, and is linear along the core segment and along the
		// sweep (which only translates). So one face that keeps both ends of the
		// core clear of the radii, by more than twice the contact tolerance, at both
		// ends of the motion proves conservative_advance's clean miss: return it
		// without running it (or the GJK it falls back to off a face).
		{
			vec3<T> q, l0, l1, rel, dl; // core ends and its motion, in the convex's frame
			add(q, rnd_base0, re0);
			box_to_local(l0, q, poly_base0, RpT, poly_id);
			if (is_capsule) {
				add(q, rnd_base0, re1);
				box_to_local(l1, q, poly_base0, RpT, poly_id);
			}
			if (poly_is_target)
				rel.set(seg.direction);
			else
				neg(rel, seg.direction);
			if (poly_id)
				dl.set(rel);
			else
				mul(dl, RpT, rel);
			const T tol = ca_tolerance(epsilon);
			const T clear = combined_radius + tol + tol;
			for (const auto & pl : cs.planes) {
				T m = dot(pl.normal, l0) - pl.distance;
				if (m <= clear)
					continue;
				if (is_capsule)
					m = tr::min_val(m, dot(pl.normal, l1) - pl.distance);
				if (m + tr::min_val(T {}, dot(pl.normal, dl)) > clear) {
					col.time = tr::one();
					return true;
				}
			}
		}
		// GJK, for a contact no face settles.
		const bool rot = rot_a || rot_b;
		mat3<Q> Rat, Rbt;
		if (rot) {
			transpose(Rat, Ra);
			transpose(Rbt, Rb);
		}
		auto gjk_closest = [&](const vec3<T> & xA, const vec3<T> & seed, T & dist, vec3<T> & n, bool & deep) {
			if (rot) {
				auto support_a = [&](const vec3<T> & dir, vec3<T> & o) { gjk_core_support(o, sh1, Ra, Rat, base_a, dir); };
				auto support_b = [&](const vec3<T> & dir, vec3<T> & o) { gjk_core_support(o, sh2, Rb, Rbt, base_b, dir); };
				gjk_core_distance<T>(support_a, support_b, xA, seed, epsilon, dist, n, deep);
			} else {
				auto support_a = [&](const vec3<T> & dir, vec3<T> & o) { gjk_core_support(o, sh1, base_a, dir); };
				auto support_b = [&](const vec3<T> & dir, vec3<T> & o) { gjk_core_support(o, sh2, base_b, dir); };
				gjk_core_distance<T>(support_a, support_b, xA, seed, epsilon, dist, n, deep);
			}
		};
		advance([&](const vec3<T> & p0, const vec3<T> & p1, const vec3<T> & pbase, const vec3<T> & xA,
		            const vec3<T> & seed, T & dist, vec3<T> & n, bool & deep) {
			vec3<T> l0, l1; // the core in the convex's local frame
			box_to_local(l0, p0, pbase, RpT, poly_id);
			box_to_local(l1, p1, pbase, RpT, poly_id);
			int face;
			if (!convex_face_core_closest(cs, l0, l1, dist, face, epsilon)) {
				gjk_closest(xA, seed, dist, n, deep); // already outward from the target
				return false;
			}
			deep = false;
			if (poly_id)
				n.set(cs.planes[face].normal);
			else
				mul(n, Rp, cs.planes[face].normal);
			return true;
		});
	}
	if (!res.valid)
		return false;
	fill_from_sweep(col, seg, res, res.hit);
	return true;
}

// ── Oriented polytope × polytope (box/convex, either side rotated) ───────────
//
// The axis-aligned polytope branches in test_solid (trace_aa_box / Minkowski
// difference) ignore a solid's orientation. Rounded×polytope is covered by the
// GJK path, but polytope×polytope deliberately avoids GJK (zero combined radius
// resolves contact at dist≈0 and loses fixed-point precision — see
// gjk_eligible_pair). For an oriented pair we instead reduce to a point-vs-
// convex_solid sweep against the Minkowski configuration-space obstacle (CSO)
//   N = S_B ⊖ S_A = { b − a : a ∈ A(s1, mover), b ∈ B(s2, target) }
// and trace it with the exact, plane-based trace_convex_solid: A overlaps B after
// moving by t·dir iff the point t·dir lies inside N.
//
// CSO planes are built at each candidate normal's *support distance* h_N(n) =
// sup_B(n) + sup_A(−n), which is tangent to N — it never cuts inside, so any set
// of normals gives a bounding superset and adding more only tightens it toward
// exact (never a false negative). Including both shapes' face normals bounds N;
// adding the edge-edge cross products tightens OBB×OBB to exact. A degenerate
// (near-zero) cross product is simply skipped. Verts/normals are built relative to
// the mover's reference (seg.origin) so sup_*() stays in shape-local magnitudes,
// keeping fixed16 dot products well inside range (N itself sits near the origin).

// World-space (mover-relative) description of a polytope for the CSO build: what
// its support heights are read from, its outward face normals, and its edge
// directions. A convex carries its vertices. A box carries none: its height along d
// is d·centre + Σ|d·axis_i|·half_i, four dot products where its eight corners
// would be eight.
template <typename T> struct world_polytope {
	std::vector<vec3<T>> verts;   // convex only
	std::vector<vec3<T>> normals; // outward face normals
	std::vector<vec3<T>> edges;   // edge directions (need not be unit); a box's three unit axes
	bool is_box = false;
	vec3<T> center, half;         // box only: centre, and half extents along edges[0..2]

	bool empty() const { return !is_box && verts.empty(); }

	// Support heights along d and along −d. A box's two share everything but the
	// sign of the centre term.
	void support_pair(const vec3<T> & d, T & along, T & against) const {
		using tr = scalar_traits<T>;
		if (is_box) {
			const T c = dot(d, center);
			const T r = tr::abs(dot(d, edges[0])) * half.x + tr::abs(dot(d, edges[1])) * half.y +
			            tr::abs(dot(d, edges[2])) * half.z;
			along = r + c;
			against = r - c;
			return;
		}
		// One pass: the height along −d is minus the lowest along d.
		T hi = dot(d, verts[0]);
		T lo = hi;
		for (size_t i = 1; i < verts.size(); ++i) {
			const T dp = dot(d, verts[i]);
			if (dp > hi)
				hi = dp;
			else if (dp < lo)
				lo = dp;
		}
		along = hi;
		against = -lo;
	}
};

// R's images of the x, y and z unit axes. Those are R's columns, exactly, so with
// one scalar type for both there is nothing to multiply.
template <typename T, typename Q> inline void rotated_axes(vec3<T> (&ax)[3], const mat3<Q> & R) {
	if constexpr (std::is_same_v<T, Q>) {
		for (int k = 0; k < 3; ++k)
			ax[k].set(R.data[k * 3], R.data[k * 3 + 1], R.data[k * 3 + 2]);
	} else {
		mul(ax[0], R, constants<T>::x_unit_vec3());
		mul(ax[1], R, constants<T>::y_unit_vec3());
		mul(ax[2], R, constants<T>::z_unit_vec3());
	}
}

// Fill `wp` for a box or convex shape rotated by R and placed at `base` (already
// mover-relative). For a box: its centre and half extents, the 6 ±axis face
// normals, and the 3 axes as edge directions. For a convex: rotated vertices, plane
// normals and edge directions (ensure_edges).
template <typename T, typename Q>
inline void build_world_polytope(world_polytope<T> & wp, const shape<T, Q> * sh,
                                 const mat3<Q> & R, const vec3<T> & base) {
	using tr = scalar_traits<T>;
	wp.verts.clear();
	wp.normals.clear();
	wp.edges.clear();
	wp.is_box = sh->get_type() == shape_type::box;

	if (wp.is_box) {
		const aa_box<T> & b = sh->get_box();
		vec3<T> center;
		add(center, b.mins, b.maxs);
		mul(center, tr::half());
		sub(wp.half, b.maxs, b.mins);
		mul(wp.half, tr::half());
		mul(wp.center, R, center);
		add(wp.center, base);
		vec3<T> ax[3];
		rotated_axes(ax, R);
		for (int i = 0; i < 3; ++i) {
			wp.normals.push_back(ax[i]);
			wp.normals.push_back(-ax[i]);
			wp.edges.push_back(ax[i]);
		}
		return;
	}

	// convex_solid: rotated once for each orientation (shape::rotated_convex), then
	// placed at `base`, the same bits as rotating every time.
	auto & rc = sh->get_rotated_convex();
	if (!rc.valid || rc.by != R) {
		const convex_solid<T> & cs = sh->get_convex_solid();
		ensure_vertices(cs);
		ensure_edges(cs);
		rc.verts.clear();
		rc.normals.clear();
		rc.edges.clear();
		for (const auto & v : cs.vertices) {
			vec3<T> w;
			mul(w, R, v);
			rc.verts.push_back(w);
		}
		for (const auto & p : cs.planes) {
			vec3<T> n;
			mul(n, R, p.normal);
			rc.normals.push_back(n);
		}
		for (const auto & e : cs.edges) {
			vec3<T> w;
			mul(w, R, e);
			rc.edges.push_back(w);
		}
		rc.by = R;
		rc.valid = true;
	}
	for (const auto & v : rc.verts) {
		vec3<T> w;
		add(w, v, base);
		wp.verts.push_back(w);
	}
	wp.normals.assign(rc.normals.begin(), rc.normals.end());
	wp.edges.assign(rc.edges.begin(), rc.edges.end());
}

// Coincident planes are common in a CSO build (a box edge direction crossed with the
// other box's axis reproduces a face normal), and an exact duplicate makes the
// plane-based trace reject its own entry under fixed-point rounding: the point
// recomputed at the entry plane's TOI lands an ulp *outside* its twin, failing the
// strict "inside all other planes" test. These drop a normal already carried at
// (near-)equal distance — same half-space, so the CSO is unchanged.
template <typename T> constexpr T cso_same_distance() { return scalar_traits<T>::from_milli(1); }
template <typename T> constexpr T cso_same_normal() { return scalar_traits<T>::from_milli(999); }

// N's support distance along n, h_N(n) = sup_B(n) + sup_A(−n): the distance of its
// tangent plane with normal n.
template <typename T>
HOP_FORCE_INLINE T cso_support(const world_polytope<T> & A, const world_polytope<T> & B, const vec3<T> & n) {
	T a_along, a_against, b_along, b_against;
	A.support_pair(n, a_along, a_against);
	B.support_pair(n, b_along, b_against);
	return b_along + a_against;
}

// Add N's tangent planes along n and −n, each unless one of the first `scan` planes
// of `out` already is it. One pass serves both signs: a plane's normal dotted with −n
// is that dot negated.
template <typename T>
inline void add_cso_plane_pair(convex_solid<T> & out, const world_polytope<T> & A, const world_polytope<T> & B,
                               const vec3<T> & n, bool negative_first, size_t scan) {
	using tr = scalar_traits<T>;
	T a_along, a_against, b_along, b_against;
	A.support_pair(n, a_along, a_against);
	B.support_pair(n, b_along, b_against);
	const T d_pos = b_along + a_against;
	const T d_neg = b_against + a_along;
	bool have_pos = false, have_neg = false;
	for (size_t i = 0; i < scan; ++i) {
		const plane<T> & p = out.planes[i];
		const T c = dot(p.normal, n);
		if (c > cso_same_normal<T>() && tr::abs(p.distance - d_pos) <= cso_same_distance<T>())
			have_pos = true;
		else if (-c > cso_same_normal<T>() && tr::abs(p.distance - d_neg) <= cso_same_distance<T>())
			have_neg = true;
	}
	if (negative_first && !have_neg)
		out.planes.push_back(plane<T>(-n, d_neg));
	if (!have_pos)
		out.planes.push_back(plane<T>(n, d_pos));
	if (!negative_first && !have_neg)
		out.planes.push_back(plane<T>(-n, d_neg));
}

// The edge × edge planes of the CSO, ±(edge_A × edge_B), added to `out` after its
// face planes (build_polytope_cso).
template <typename T>
inline void add_cso_edge_planes(convex_solid<T> & out, const world_polytope<T> & A,
                                const world_polytope<T> & B, T epsilon) {
	for (const auto & ea : A.edges) {
		for (const auto & eb : B.edges) {
			vec3<T> n;
			cross(n, ea, eb);
			if (!normalize_carefully(n, epsilon))
				continue; // parallel edges — degenerate, skip (only loosens the bound)
			add_cso_plane_pair(out, A, B, n, false, out.planes.size());
		}
	}
}

// Build the CSO N = S_B ⊖ S_A as a convex_solid. Each plane is the tangent of N
// in some candidate normal direction n, at distance h_N(n) = sup_B(n)+sup_A(−n):
// B's face normals, A's face normals negated, and ±(edge_A × edge_B). With
// `faces_only`, just the face planes: add_cso_edge_planes adds the rest, the same
// planes in the same order.
template <typename T>
inline void build_polytope_cso(convex_solid<T> & out, const world_polytope<T> & A,
                               const world_polytope<T> & B, T epsilon, bool faces_only = false) {
	using tr = scalar_traits<T>;
	out.planes.clear();
	out.vertices.clear();
	out.planes.reserve(A.normals.size() + B.normals.size() + A.edges.size() * B.edges.size() * 2);
	auto add_one = [&](const vec3<T> & n) {
		const T d = cso_support(A, B, n);
		for (const auto & p : out.planes) {
			if (dot(p.normal, n) > cso_same_normal<T>() && tr::abs(p.distance - d) <= cso_same_distance<T>())
				return;
		}
		out.planes.push_back(plane<T>(n, d));
	};
	// A box's face normals are its axes in both signs, in the order
	// build_world_polytope pushed them, and no two of them can be the same plane:
	// B's need no scan at all, A's only one over B's.
	if (B.is_box) {
		for (const auto & eb : B.edges)
			add_cso_plane_pair(out, A, B, eb, false, 0);
	} else {
		for (const auto & nb : B.normals)
			add_one(nb);
	}
	if (A.is_box) {
		const size_t b_planes = out.planes.size();
		for (const auto & ea : A.edges)
			add_cso_plane_pair(out, A, B, ea, true, b_planes);
	} else {
		for (const auto & na : A.normals)
			add_one(-na);
	}
	if (!faces_only)
		add_cso_edge_planes(out, A, B, epsilon);
}

// One face of a box can be the whole CSO. When the other polytope stays, all sweep
// long, inside that face's extent along the box's other two axes, and beyond the box's
// centre on the face's side, it can meet the box only through that face: the box is
// then, for it, the half-space behind the face, and N is the single tangent plane along
// the face normal. Every other candidate plane is tangent to N too, so none can give
// a larger signed distance there, and the sweep sees what the full build would. Exact
// for a box at any orientation. A body over the floor away from the walls, or against
// a wall away from the floor, takes this path; near the face's edges, or round its
// side, build_polytope_cso does the full job. `slack` keeps the other that far inside
// the face, and must cover the margin the sweep inflates the planes by.
//
// That holds while the other is outside the box, and while it overlaps it no deeper
// through the face than it keeps from the side faces: for any direction n, the
// separation along n is at most |n_k|·(the face's) + Σ_j |n_j|·(−clearance_j), which
// with Σ|n_i| ≥ 1 is no more than the face's own. Sunk deeper, as a thin slab's far
// side face can be, the shortest way out may be sideways, and a lone face plane would
// push the other out through the wrong side; the full build handles that.
//
// Past one edge of the box — inside its extent along that edge, beyond its centre on
// both other axes — the other can meet it only through the two faces at the edge or
// the edge itself: the box is the wedge behind those faces. A wedge has no corners, so
// N's faces are the two face planes and ±(edge × each edge of the other), and those
// are all the planes needed: for an octahedron, 14 where the full build makes about
// 50. A body in the corner of a floor and a wall takes this path against both: it
// pokes past the floor's edge into the wall and below the wall's foot into the floor.
// Overlapping, the same bound holds with the wedge's separation for the face's and the
// clearance along the edge for the side faces', so the other may sink as far into the
// wedge as it keeps from the box's ends.
//
// Returns false, leaving `out` alone, when neither shape is a box with such a face or
// edge.
template <typename T>
inline bool build_face_cso(convex_solid<T> & out, const world_polytope<T> & A, const world_polytope<T> & B,
                           const vec3<T> & motion, T slack, T epsilon) {
	using tr = scalar_traits<T>;
	// `box_is_target`: the box is B, fixed, and the other moves by `motion`; otherwise
	// the box is the mover A, and the other moves, as the box sees it, by −motion.
	auto try_box = [&](const world_polytope<T> & box, const world_polytope<T> & other, bool box_is_target) {
		if (!box.is_box)
			return false;
		const T half[3] = {box.half.x, box.half.y, box.half.z};
		T lo[3], hi[3], c[3];
		for (int k = 0; k < 3; ++k) {
			const vec3<T> & e = box.edges[k];
			T up, down; // the other's support along e and along −e
			other.support_pair(e, up, down);
			T m = dot(motion, e);
			if (!box_is_target)
				m = -m;
			hi[k] = up + tr::max_val(m, T {});
			lo[k] = -down + tr::min_val(m, T {});
			c[k] = dot(box.center, e);
		}
		// How far the other keeps, all sweep long, inside the box's two faces on axis k
		// (negative when it pokes out past either), and how far it lies beyond the face
		// on axis k that it is on the side of (negative when it sinks into it; s = ±1
		// is that side, 0 when the other straddles the box's centre).
		auto clearance = [&](int k) { return tr::min_val(lo[k] - (c[k] - half[k]), (c[k] + half[k]) - hi[k]); };
		auto beyond = [&](int k, int & s) {
			s = lo[k] > c[k] ? 1 : hi[k] < c[k] ? -1 : 0;
			return s > 0 ? lo[k] - (c[k] + half[k]) : (c[k] - half[k]) - hi[k];
		};
		for (int k = 0; k < 3; ++k) {
			const int j1 = (k + 1) % 3, j2 = (k + 2) % 3;
			const T room = tr::min_val(clearance(j1), clearance(j2));
			if (!(room > slack))
				continue;
			int s;
			const T depth = beyond(k, s);
			// Sunk deeper through this face than it keeps from the side faces, the other
			// may get out quicker sideways, which a lone face plane can't see.
			if (s == 0 || depth < -room)
				continue;
			const vec3<T> f = s > 0 ? box.edges[k] : -box.edges[k]; // the face's outward normal
			// N = S_B ⊖ S_A: B's face normals as they are, A's negated (as in
			// build_polytope_cso), each at h_N(n) = sup_B(n) + sup_A(−n).
			const vec3<T> n = box_is_target ? f : -f;
			const T d = cso_support(A, B, n);
			out.planes.clear();
			out.vertices.clear();
			out.planes.push_back(plane<T>(n, d));
			return true;
		}
		// The edge case: inside along one axis, beyond the centre on the other two. The
		// wedge's own distance is at least the larger of the two faces', so that within
		// the clearance along the edge keeps the box's end faces out of it.
		int along = -1;
		vec3<T> face[2];
		for (int k = 0; k < 3 && along < 0; ++k) {
			const T room = clearance(k);
			if (!(room > slack))
				continue;
			const int j[2] = {(k + 1) % 3, (k + 2) % 3};
			int s[2];
			const T d0 = beyond(j[0], s[0]), d1 = beyond(j[1], s[1]);
			if (s[0] == 0 || s[1] == 0 || tr::max_val(d0, d1) < -room)
				continue;
			along = k;
			for (int i = 0; i < 2; ++i)
				face[i] = s[i] > 0 ? box.edges[j[i]] : -box.edges[j[i]];
		}
		if (along < 0)
			return false;
		out.planes.clear();
		out.vertices.clear();
		for (int i = 0; i < 2; ++i) {
			const vec3<T> n = box_is_target ? face[i] : -face[i];
			out.planes.push_back(plane<T>(n, cso_support(A, B, n)));
		}
		// edge_A × edge_B, in that order, as build_polytope_cso crosses them
		const vec3<T> & e = box.edges[along];
		for (const auto & eo : other.edges) {
			vec3<T> n;
			if (box_is_target)
				cross(n, eo, e);
			else
				cross(n, e, eo);
			if (!normalize_carefully(n, epsilon))
				continue; // parallel edges: no plane
			add_cso_plane_pair(out, A, B, n, false, out.planes.size());
		}
		return true;
	};
	return try_box(B, A, true) || try_box(A, B, false);
}

// A triangle as a flat polytope for the CSO build: its corners, both faces, and its
// edge directions. Against a convex polytope that is the whole separating-axis set
// (the triangle's normal, the polytope's faces, edge × edge), so the CSO is exact.
// The corners are mover-relative, like any world_polytope's.
template <typename T>
inline void build_triangle_polytope(world_polytope<T> & wp, const vec3<T> & a, const vec3<T> & b,
                                    const vec3<T> & c, const vec3<T> & n, T epsilon) {
	wp.is_box = false;
	wp.verts.assign({a, b, c});
	wp.normals.assign({n, -n});
	wp.edges.clear();
	const vec3<T> * corner[3] = {&a, &b, &c};
	for (int k = 0; k < 3; ++k) {
		vec3<T> e;
		sub(e, *corner[(k + 1) % 3], *corner[k]);
		if (normalize_carefully(e, epsilon))
			wp.edges.push_back(e);
	}
}

// Signed distance of the config point `x` to a CSO plane set: max_i(n_i·x − d_i).
// Positive is the gap, negative the overlap; it is exact inside and a lower bound on
// the gap outside, which is what conservative advancement needs. Returns the plane
// it came from, or -1 for an empty set.
template <typename T>
inline int cso_signed_distance(const convex_solid<T> & cso, const vec3<T> & x, T & dist) {
	using tr = scalar_traits<T>;
	dist = -tr::default_max_position_component();
	int best = -1;
	for (int i = 0; i < static_cast<int>(cso.planes.size()); ++i) {
		const T d = dot(cso.planes[i].normal, x) - cso.planes[i].distance;
		if (d > dist) {
			dist = d;
			best = i;
		}
	}
	return best;
}

// Sweeps the config point from the origin by `motion` through a CSO plane set,
// inflated first by `margin` (which changes `cso`), with conservative advancement on
// the plane-exact signed distance: no GJK simplex, no fixed-point precision loss.
template <typename T>
inline void sweep_cso(gjk_sweep_result<T> & res, convex_solid<T> & cso, const vec3<T> & motion, T margin, T epsilon,
                      bool discovery = false) {
	if (margin > T {})
		for (auto & p : cso.planes)
			p.distance = p.distance + margin;
	conservative_advance<T>(res, motion, T {} /*combined_radius*/, epsilon,
	    [&](const vec3<T> & xA, const vec3<T> &, T & dist, vec3<T> & n, bool & deep) {
		    deep = false;
		    const int bi = cso_signed_distance(cso, xA, dist);
		    if (bi >= 0)
			    n.set(cso.planes[bi].normal); // outward from the target toward the mover
		    else
			    n.reset();
	    }, discovery);
}

// Oriented polytope×polytope swept trace. Mirrors trace_pair_gjk's placement math
// (Ri = solid_orientation · shape_local_rotation; base = solid_position +
// solid_orientation · local_position), builds N relative to the mover's reference
// (seg.origin) so support magnitudes stay shape-local, then sweeps t·dir through N.
template <typename T, typename Q>
inline void trace_pair_oriented_polytope(collision<T, Q> & col, const segment<T> & seg,
                                         solid<T, Q> * s1, solid<T, Q> * s2, shape<T, Q> * sh1, shape<T, Q> * sh2,
                                         const vec3<T> & lp1, const vec3<T> & lp2, T margin, T epsilon,
                                         bool discovery = false) {
	using tr = scalar_traits<T>;
	mat3<Q> R1, R2;
	world_rotation(R1, s1, sh1);
	world_rotation(R2, s2, sh2);
	// Mover-relative bases (subtract seg.origin from each world base):
	//   base1 − seg.origin = orientation1 · lp1
	//   base2 − seg.origin = (s2.position − s1.position) + orientation2 · lp2
	vec3<T> base1, base2;
	mul(base1, s1->get_orientation(), lp1);
	mul(base2, s2->get_orientation(), lp2);
	vec3<T> rel;
	sub(rel, s2->get_position(), seg.origin);
	add(base2, rel);

	// Per-thread scratch: clear() keeps capacity, so a warm tick allocates nothing.
	HOP_THREAD_LOCAL world_polytope<T> A, B;
	HOP_THREAD_LOCAL convex_solid<T> cso;
	build_world_polytope(A, sh1, R1, base1);
	build_world_polytope(B, sh2, R2, base2);
	if (A.empty() || B.empty())
		return; // malformed convex — leave col untouched (no hit)

	if (!build_face_cso(cso, A, B, seg.direction, margin + ca_tolerance(epsilon) + ca_tolerance(epsilon), epsilon)) {
		// Face planes first, as a separating-axis test tries face axes before edge
		// pairs. The sweep's distance is the largest over N's planes, so one plane
		// that keeps the config point clear, by more than conservative advancement's
		// tolerance, at both ends of the motion (and so all along it: it is linear)
		// proves a miss, the miss the full set would find. Most full builds are such
		// misses, and the edge × edge planes are most of a build's work.
		build_polytope_cso(cso, A, B, epsilon, true);
		const T clear = ca_tolerance(epsilon) + ca_tolerance(epsilon);
		for (const auto & p : cso.planes) {
			const T d = p.distance + margin;
			if (-d > clear && dot(p.normal, seg.direction) - d > clear) {
				col.time = tr::one();
				return;
			}
		}
		add_cso_edge_planes(cso, A, B, epsilon);
	}

	// Sweep the config point (origin, moving by seg.direction) through N using
	// conservative advancement, with the CSO's exact deepest-face signed distance as
	// the closest-point function. trace_convex_solid's per-face swept entry MISSES an
	// edge/vertex contact (the entry point on one face lands a hair outside an
	// adjacent face and is rejected), so a body resting on a rotated edge is un-caught
	// every frame and jitters/sinks. conservative_advance owns the swept-contact
	// semantics (resting, tangential-free, undershoot) the same way it does for the
	// GJK/rounded pairs — but here the distance is the plane-exact `max_i(n_i·xA −
	// d_i)`, so there is no GJK simplex and no fixed-point precision loss. Signed:
	// >0 separated (the true surface gap), ~0 touching, <0 penetrating.
	gjk_sweep_result<T> res;
	sweep_cso(res, cso, seg.direction, margin, epsilon, discovery);
	fill_from_sweep(col, seg, res, res.valid && res.hit);
}

// True when any of the pair's solid orientations or shape local rotations is
// non-identity, i.e. the axis-aligned fast paths would be wrong. Four cached flags,
// so the identity polytope path stays cheap.
template <typename T, typename Q>
inline bool pair_is_oriented(const solid<T, Q> * s1, const solid<T, Q> * s2,
                             const shape<T, Q> * sh1, const shape<T, Q> * sh2) {
	return s1->is_oriented() || s2->is_oriented() || sh1->is_rotated() || sh2->is_rotated();
}

// A rounded shape's core in the world, relative to its solid's position: the sphere's
// centre or the capsule's spine start in `o`, the spine in `d` (zero for a sphere).
template <typename T, typename Q>
inline void rounded_core_offset(vec3<T> & o, vec3<T> & d, T & radius, const solid<T, Q> * s, const shape<T, Q> * sh) {
	mat3<Q> R;
	world_rotation(R, s, sh);
	mul(o, s->get_orientation(), sh->get_local_position());
	vec3<T> core;
	if (sh->get_type() == shape_type::capsule) {
		const auto & c = sh->get_capsule();
		mul(core, R, c.origin);
		mul(d, R, c.direction);
		radius = c.radius;
	} else {
		mul(core, R, sh->get_sphere().origin);
		d.reset();
		radius = sh->get_sphere().radius;
	}
	add(o, core);
}

// The stretch of `a` that runs beside `b`, as fractions of a's length. False when there is
// none: they meet end on, or square across each other.
template <typename T>
inline bool shared_stretch(T & lo, T & hi, const segment<T> & a, const segment<T> & b, T epsilon) {
	using tr = scalar_traits<T>;
	vec3<T> ua(a.direction), r;
	const T la = length(ua);
	if (!normalize_carefully(ua, epsilon))
		return false;
	sub(r, b.origin, a.origin);
	lo = dot(r, ua); // b's two ends along a
	hi = lo + dot(b.direction, ua);
	if (hi < lo)
		std::swap(lo, hi);
	lo = tr::max_val(lo, T {});
	hi = tr::min_val(hi, la);
	if (hi - lo <= epsilon)
		return false;
	lo = lo / la;
	hi = hi / la;
	return true;
}

// Do the two lie along each other, within 11 degrees?
template <typename T>
inline bool lie_together(const segment<T> & a, const segment<T> & b, T epsilon) {
	using tr = scalar_traits<T>;
	vec3<T> ua(a.direction), ub(b.direction);
	return normalize_carefully(ua, epsilon) && normalize_carefully(ub, epsilon) &&
	       tr::abs(dot(ua, ub)) > tr::from_milli(980);
}

// Where two capsules touch, s1 standing at `at`: on s1's surface, off the point of its spine
// nearest the other's, or halfway along the stretch they share when they lie side by side.
// `n` runs from s2 to s1.
template <typename T, typename Q>
inline void capsule_pair_contact_point(const solid<T, Q> * s1, const shape<T, Q> * sh1, const vec3<T> & at,
                                       const solid<T, Q> * s2, const shape<T, Q> * sh2, const vec3<T> & n,
                                       T epsilon, vec3<T> & out) {
	// About s2's position, so fixed point's products stay small far from the origin.
	segment<T> a, b;
	T r1, r2;
	rounded_core_offset(a.origin, a.direction, r1, s1, sh1);
	rounded_core_offset(b.origin, b.direction, r2, s2, sh2);
	add(a.origin, at);
	sub(a.origin, s2->get_position());
	vec3<T> on_a, on_b, off;
	T lo, hi;
	if (lie_together(a, b, epsilon) && shared_stretch(lo, hi, a, b, epsilon)) {
		mul(on_a, a.direction, (lo + hi) * scalar_traits<T>::half());
		add(on_a, a.origin);
	} else {
		project(on_a, on_b, a, b, epsilon);
	}
	mul(off, n, r1);
	sub(on_a, off);
	add(out, on_a, s2->get_position());
}

// Would the axis-aligned rounded×rounded branches in test_solid be wrong for this pair?
// They take a capsule's spine and every offset as they are in the shape's own frame, which
// is the world's only while nothing is turned. Two bare spheres on their centres don't care.
template <typename T, typename Q>
inline bool rounded_pair_needs_orientation(const solid<T, Q> * s1, const solid<T, Q> * s2,
                                           const shape<T, Q> * sh1, const shape<T, Q> * sh2) {
	if (!is_rounded_shape(sh1->get_type()) || !is_rounded_shape(sh2->get_type()) || !pair_is_oriented(s1, s2, sh1, sh2))
		return false;
	if (sh1->get_type() == shape_type::capsule || sh2->get_type() == shape_type::capsule)
		return true;
	return !is_zero(sh1->get_local_position()) || !is_zero(sh2->get_local_position()) ||
	       !is_zero(sh1->get_sphere().origin) || !is_zero(sh2->get_sphere().origin);
}

// Sweep s1's rounded shape along seg against s2's, both cores turned into the world.
// The same exact analytic traces as the axis-aligned branches (sphere, capsule, and
// the two-spine parallelogram), fed world-space spines.
template <typename T, typename Q>
void trace_pair_oriented_rounded(collision<T, Q> & col, const segment<T> & seg, const solid<T, Q> * s1,
                                 const solid<T, Q> * s2, const shape<T, Q> * sh1, const shape<T, Q> * sh2,
                                 T margin, T epsilon, bool exact) {
	vec3<T> o1, d1, o2, d2;
	T r1, r2;
	rounded_core_offset(o1, d1, r1, s1, sh1);
	rounded_core_offset(o2, d2, r2, s2, sh2);
	// Where s1's reference point stands when its core's start touches s2's core start.
	vec3<T> base;
	add(base, s2->get_position(), o2);
	sub(base, o1);
	const T r = r1 + r2 + margin;
	const bool cap1 = sh1->get_type() == shape_type::capsule, cap2 = sh2->get_type() == shape_type::capsule;
	if (cap1 && cap2) {
		trace_capsule_capsule(col, seg, base, d1, d2, r, epsilon, exact);
	} else if (cap1 || cap2) {
		vec3<T> dir(d2);
		if (cap1)
			neg(dir, d1);
		capsule<T> cap;
		cap.set(base, dir, r);
		trace_capsule(col, seg, cap, epsilon, exact);
	} else {
		sphere<T> sph;
		sph.set(base, r);
		trace_sphere(col, seg, sph, epsilon, exact);
	}
}

// ============================================================================
// Contact manifolds
// ============================================================================
//
// hop resolves a pair at ONE point, and support() on a tilted box returns a CORNER.
// One tick of gravity's impulse on a corner lever is worth several rad/s on a light
// body, so the box tips, catches the next corner, and rocks there forever. Nothing
// accumulates, so damping does not touch it. The fix is more points: a box resting on
// a face wants three or four, each with its OWN gap, so the solver can see that one
// corner is 3 mm deep while the opposite one is 8 mm clear and level the body instead
// of rocking it.
//
// The manifold is REGENERATED EVERY TICK by face clipping (Box2D / Jolt), not
// accumulated across ticks (Bullet / PhysX PCM). The incremental scheme needs the body
// to MOVE to discover points and degrades under rotation, because its cached points
// witness an orientation the body has since left — and a body that has nearly stopped
// while rotating slightly is precisely what we are here to fix. Clipping is complete on
// the first tick of contact. Nothing geometric persists; the accumulated impulses do,
// keyed by a feature ID, so warm-starting still works.

// One face of a polytope, in world space (mover-relative), wound counter-clockwise
// about its own outward normal — which is what makes cross(edge, normal) the outward
// side-plane normal the clipper needs.
template <typename T> struct manifold_face {
	static constexpr int max_verts = 12;
	vec3<T> verts[max_verts];
	int count = 0;
	vec3<T> normal;      // outward, unit
	T distance {};       // dot(normal, verts[0]) — the face plane
	int index = 0;       // which face of the shape, for the feature ID
};

// Pack the features that produced a contact point into the warm-start key. It must be
// STABLE across ticks for an unchanging contact — that is the entire warm-start
// contract — and DIFFERENT for genuinely different points, or two points trade
// accumulators and buzz. Everything here is an index, never a float, so it cannot
// drift: which body was the reference, which shape of each compound solid, which face
// on each, which vertex of the incident face (or which of its edges was cut), and by
// which reference edge.
inline uint32_t manifold_feature_id(bool ref_is_partner, int shape_a, int shape_b,
                                    int ref_face, int inc_face, int inc_tag, int ref_tag) {
	auto pack = [](int v, int bits) { return static_cast<uint32_t>(v & ((1 << bits) - 1)); };
	return (static_cast<uint32_t>(ref_is_partner ? 1u : 0u) << 31) |
	       (pack(shape_a, 3) << 28) | (pack(shape_b, 3) << 25) |
	       (pack(ref_face, 6) << 19) | (pack(inc_face, 6) << 13) |
	       (pack(inc_tag, 7) << 6) | pack(ref_tag, 6);
}

// The face of `sh` whose outward normal is most aligned with `dir`, in world space
// (R·local + base). Boxes give their six faces exactly; a convex_solid gives the plane
// most aligned with dir and the vertices lying on it, wound about the normal. Returns
// false for a shape that has no faces (sphere, capsule, traceable) or a degenerate one.
template <typename T, typename Q>
inline bool build_support_face(manifold_face<T> & out, const shape<T, Q> * sh, const mat3<Q> & R,
                               const vec3<T> & base, const vec3<T> & dir, T epsilon) {
	using tr = scalar_traits<T>;
	out.count = 0;
	auto to_world = [&](const vec3<T> & local, vec3<T> & w) {
		mul(w, R, local);
		add(w, base);
	};

	if (sh->get_type() == shape_type::box) {
		const aa_box<T> & b = sh->get_box();
		vec3<T> centre, half;
		add(centre, b.mins, b.maxs);
		mul(centre, tr::half());
		sub(half, b.maxs, b.mins);
		mul(half, tr::half());
		vec3<T> ax[3];
		rotated_axes(ax, R);
		// Most-aligned face. Strictly-greater keeps the lower index on a tie, so a
		// contact exactly on a corner picks the same face run to run.
		int best_axis = 0;
		bool best_neg = false;
		T best = -tr::default_max_position_component();
		for (int k = 0; k < 3; ++k) {
			const T d = dot(ax[k], dir);
			if (d > best) { best = d; best_axis = k; best_neg = false; }
			if (-d > best) { best = -d; best_axis = k; best_neg = true; }
		}
		const int u = (best_axis + 1) % 3;
		const int v = (best_axis + 2) % 3;
		const T sgn = best_neg ? -tr::one() : tr::one();
		// (u, v, best_axis) is right-handed, so this order is counter-clockwise about
		// +axis; a -axis face is the same ring reversed.
		const T su[4] = {  tr::one(),  tr::one(), -tr::one(), -tr::one() };
		const T sv[4] = { -tr::one(),  tr::one(),  tr::one(), -tr::one() };
		for (int i = 0; i < 4; ++i) {
			const int k = best_neg ? 3 - i : i;
			vec3<T> local(centre);
			local[best_axis] = centre[best_axis] + sgn * half[best_axis];
			local[u] = centre[u] + su[k] * half[u];
			local[v] = centre[v] + sv[k] * half[v];
			to_world(local, out.verts[i]);
		}
		out.count = 4;
		mul(out.normal, ax[best_axis], sgn);
		out.index = best_axis * 2 + (best_neg ? 1 : 0);
		out.distance = dot(out.normal, out.verts[0]);
		return true;
	}

	if (sh->get_type() != shape_type::convex_solid)
		return false;

	const convex_solid<T> & cs = sh->get_convex_solid();
	if (cs.planes.empty())
		return false;
	ensure_vertices(cs);
	if (cs.vertices.empty())
		return false;
	// Most-aligned plane, compared in world (the rotation is not a similarity for
	// non-unit normals, but plane normals are unit, so this is just dir in local).
	int best_plane = 0;
	T best = -tr::default_max_position_component();
	vec3<T> local_dir;
	{
		mat3<Q> Rt;
		transpose(Rt, R);
		mul(local_dir, Rt, dir);
	}
	for (int i = 0; i < static_cast<int>(cs.planes.size()); ++i) {
		const T d = dot(cs.planes[i].normal, local_dir);
		if (d > best) { best = d; best_plane = i; }
	}
	const plane<T> & pl = cs.planes[best_plane];
	// The vertices that lie on it. A slack tolerance here merely admits a nearly-
	// coplanar neighbour, which the clip then discards; too tight loses the face.
	const T on_plane = epsilon * tr::four();
	vec3<T> ring[manifold_face<T>::max_verts];
	int n = 0;
	for (const auto & lv : cs.vertices) {
		if (tr::abs(dot(pl.normal, lv) - pl.distance) > on_plane)
			continue;
		if (n < manifold_face<T>::max_verts)
			ring[n++] = lv;
	}
	if (n < 3)
		return false;
	// Wind them about the normal. Sorting by angle needs no atan2: two directions in
	// the face plane compare by which half they fall in and then by the sign of their
	// cross product along the normal, which is exact and fixed-point safe.
	vec3<T> centroid;
	for (int i = 0; i < n; ++i)
		add(centroid, ring[i]);
	mul(centroid, tr::one() / tr::from_int(n));
	vec3<T> t1, t2;
	{
		// Any unit perpendicular of the normal; the same choice the friction solve makes.
		if (tr::abs(pl.normal.x) < tr::from_milli(700))
			t1.set(T {}, pl.normal.z, -pl.normal.y);
		else
			t1.set(-pl.normal.z, T {}, pl.normal.x);
		if (!normalize_carefully(t1, epsilon))
			return false;
		cross(t2, pl.normal, t1);
	}
	auto angle_less = [&](const vec3<T> & a, const vec3<T> & b) {
		vec3<T> da, db;
		sub(da, a, centroid);
		sub(db, b, centroid);
		const T ax = dot(da, t1), ay = dot(da, t2);
		const T bx = dot(db, t1), by = dot(db, t2);
		const bool a_upper = (ay > T {}) || (ay == T {} && ax >= T {});
		const bool b_upper = (by > T {}) || (by == T {} && bx >= T {});
		if (a_upper != b_upper)
			return a_upper;
		return (ax * by - ay * bx) > T {};  // a is clockwise-before b within the half
	};
	for (int i = 1; i < n; ++i) {  // insertion sort: n <= 12, and it is stable
		vec3<T> key = ring[i];
		int j = i - 1;
		while (j >= 0 && angle_less(key, ring[j])) {
			ring[j + 1] = ring[j];
			--j;
		}
		ring[j + 1] = key;
	}
	for (int i = 0; i < n; ++i)
		to_world(ring[i], out.verts[i]);
	out.count = n;
	mul(out.normal, R, pl.normal);
	out.index = best_plane;
	out.distance = dot(out.normal, out.verts[0]);
	return true;
}

// The features of the mover that can be TOUCHING, given the contact normal `n` (which
// runs partner → self, so the mover reaches toward the partner along −n). Returned in
// the same mover-relative frame `base` is expressed in.
//
// This is where honesty about geometry lives. A box or convex resting on a face has a
// three- or four-point manifold and gets its support face. A capsule lying on its SIDE
// has a genuine two-point manifold — the endpoints of its inner segment — and gets
// those. A sphere, or a capsule stood on its end, touches at exactly one point and
// always will; no clipping scheme changes that, so those return 0 and are left to the
// single-contact path and to rolling resistance, which is a different mechanism for a
// different problem (see the rolling-friction coefficient).
template <typename T, typename Q>
inline int build_contact_witnesses(vec3<T> * out, int max_out, int * tags, int & face_index,
                                   const shape<T, Q> * sh, const mat3<Q> & R, const vec3<T> & base,
                                   const vec3<T> & n, T epsilon) {
	using tr = scalar_traits<T>;
	face_index = 0;
	if (max_out <= 0)
		return 0;
	vec3<T> neg_n;
	neg(neg_n, n);

	if (sh->get_type() == shape_type::capsule) {
		const capsule<T> & c = sh->get_capsule();
		vec3<T> dir;
		mul(dir, R, c.direction);
		vec3<T> dhat(dir);
		if (!normalize_carefully(dhat, epsilon))
			return 0;  // zero-length spine: a sphere in capsule clothing
		// Level enough for both ends to be down. Past this the lower end genuinely
		// carries the body and a second point would be a fiction holding it upright.
		if (tr::abs(dot(dhat, n)) > tr::from_milli(300))
			return 0;
		if (max_out < 2)
			return 0;
		vec3<T> a_end, b_end, drop;
		mul(a_end, R, c.origin);
		add(a_end, base);
		add(b_end, a_end, dir);
		mul(drop, neg_n, c.radius);  // the point of each cap that reaches the surface
		add(out[0], a_end, drop);
		add(out[1], b_end, drop);
		tags[0] = 0;
		tags[1] = 1;
		face_index = 63;  // a sentinel face: the spine, not a polygon
		return 2;
	}

	manifold_face<T> face;
	if (!build_support_face(face, sh, R, base, neg_n, epsilon))
		return 0;
	int n_out = face.count < max_out ? face.count : max_out;
	for (int i = 0; i < n_out; ++i) {
		out[i].set(face.verts[i]);
		tags[i] = i;
	}
	face_index = face.index;
	return n_out;
}

// Measure one candidate position against a reference face and turn it into a contact
// point, or reject it as out of reach. Shared by the clip and the capsule-witness paths,
// which differ in how they produce candidates and agree on everything after.
//
// The contact is anchored HALFWAY between the two surfaces: the candidate lies on one,
// its projection lies on the other, and the gap between them is carried separately in
// `separation`, so the midpoint is the least biased lever-arm origin for either body.
template <typename T>
inline bool emit_against_face(contact_point<T> & cp, const vec3<T> & candidate,
                              const manifold_face<T> & ref, const vec3<T> & point_normal,
                              const vec3<T> & origin, T keep_gap, uint32_t id) {
	using tr = scalar_traits<T>;
	// Signed gap to the reference plane. This is the TRUE surface gap — the reference
	// plane is the uninflated face — which is exactly what a touch point's separation
	// means: 0 touching, negative penetrating, positive within reach.
	const T gap = dot(ref.normal, candidate) - ref.distance;
	if (gap > keep_gap)
		return false;
	vec3<T> off;
	mul(off, ref.normal, gap * tr::half());
	sub(cp.impact, candidate, off);
	add(cp.impact, origin);
	cp.normal.set(point_normal);
	cp.separation = gap;
	cp.id = id;
	return true;
}

// One clipped point, before it becomes a contact_point: where it is, and which features
// made it.
template <typename T> struct clipped_point {
	vec3<T> position;
	int inc_tag = 0;   // surviving incident vertex index, or 0x40 | incident edge index
	int ref_tag = 0;   // 0x3F if it survived whole; else the reference edge that cut it
};

// Sutherland–Hodgman: clip the incident polygon against the reference face's SIDE
// planes (not its own plane — that is the gap test, applied by the caller). Returns the
// number of surviving points. `out` must hold at least inc.count + ref.count entries.
template <typename T>
inline int clip_face_to_face(clipped_point<T> * out, int max_out, const manifold_face<T> & ref,
                             const manifold_face<T> & inc, T epsilon) {
	using tr = scalar_traits<T>;
	clipped_point<T> buf[2][manifold_face<T>::max_verts * 2];
	int counts[2] = { 0, 0 };
	int cur = 0;
	for (int i = 0; i < inc.count; ++i) {
		buf[0][i].position.set(inc.verts[i]);
		buf[0][i].inc_tag = i;
		buf[0][i].ref_tag = 0x3F;
	}
	counts[0] = inc.count;

	for (int e = 0; e < ref.count && counts[cur] > 0; ++e) {
		const vec3<T> & p0 = ref.verts[e];
		const vec3<T> & p1 = ref.verts[(e + 1) % ref.count];
		vec3<T> edge, side;
		sub(edge, p1, p0);
		cross(side, edge, ref.normal);  // outward, given CCW winding about ref.normal
		if (!normalize_carefully(side, epsilon))
			continue;  // degenerate edge: it constrains nothing
		const T limit = dot(side, p0);
		const int nxt = cur ^ 1;
		int n = 0;
		const int m = counts[cur];
		for (int i = 0; i < m; ++i) {
			const clipped_point<T> & a = buf[cur][i];
			const clipped_point<T> & b = buf[cur][(i + 1) % m];
			const T da = dot(side, a.position) - limit;
			const T db = dot(side, b.position) - limit;
			if (da <= T {}) {
				if (n < manifold_face<T>::max_verts * 2)
					buf[nxt][n++] = a;
			}
			if ((da > T {}) != (db > T {})) {
				const T denom = da - db;
				if (tr::abs(denom) > epsilon && n < manifold_face<T>::max_verts * 2) {
					vec3<T> d, x;
					sub(d, b.position, a.position);
					mul(d, da / denom);
					add(x, a.position, d);
					clipped_point<T> & cp = buf[nxt][n++];
					cp.position.set(x);
					// The cut point belongs to the incident EDGE a->b and the reference
					// edge that cut it — both indices, so the id is stable while the
					// geometry is.
					cp.inc_tag = 0x40 | (a.inc_tag & 0x3F);
					cp.ref_tag = e;
				}
			}
		}
		counts[nxt] = n;
		cur = nxt;
	}

	int n = counts[cur];
	if (n > max_out)
		n = max_out;
	for (int i = 0; i < n; ++i)
		out[i] = buf[cur][i];
	return n;
}

// Reduce a point set to at most `keep`, deterministically: the deepest point, then the
// one furthest from it, then whichever remaining point is furthest from everything
// already chosen. That last rule is farthest-point sampling, which on a convex patch
// picks out the widest supporting polygon — the property the classic
// "maximize the quadrilateral's area" rule is after, generalised to any `keep` and with
// no signed areas to get the sign of. Ties break by INDEX, never by float comparison
// order: a manifold that reduced differently run to run would desync a server from a
// client replaying the same tick, and hop already pays attention to this (see
// solid::solve_id_).
template <typename T>
inline int reduce_manifold(contact_point<T> * pts, int count, int keep) {
	if (count <= keep || keep <= 0)
		return count < 0 ? 0 : count;
	int chosen[max_manifold_points];
	int nchosen = 0;

	int deepest = 0;
	for (int i = 1; i < count; ++i) {
		if (pts[i].separation < pts[deepest].separation)
			deepest = i;
	}
	chosen[nchosen++] = deepest;

	// The difference of two world points is already patch-sized, so there is nothing to
	// re-base against: only the squared length can overflow, and that is the same number
	// either way.
	auto dist2 = [&](int i, int j) { return length_squared(pts[i].impact, pts[j].impact); };

	while (nchosen < keep) {
		int best = -1;
		T best_score {};
		for (int i = 0; i < count; ++i) {
			bool already = false;
			for (int c = 0; c < nchosen; ++c)
				already |= (chosen[c] == i);
			if (already)
				continue;
			T score = dist2(i, chosen[0]);
			for (int c = 1; c < nchosen; ++c) {
				const T d = dist2(i, chosen[c]);
				if (d < score)
					score = d;
			}
			if (best < 0 || score > best_score) {  // strictly greater ⇒ lower index wins ties
				best = i;
				best_score = score;
			}
		}
		if (best < 0)
			break;
		chosen[nchosen++] = best;
	}

	// Compact in ascending original order so the output ordering is a function of the
	// input ordering alone.
	for (int i = 0; i < nchosen; ++i) {
		for (int j = i + 1; j < nchosen; ++j) {
			if (chosen[j] < chosen[i]) {
				const int t = chosen[i];
				chosen[i] = chosen[j];
				chosen[j] = t;
			}
		}
	}
	contact_point<T> tmp[max_manifold_points];
	for (int i = 0; i < nchosen; ++i)
		tmp[i] = pts[chosen[i]];
	for (int i = 0; i < nchosen; ++i)
		pts[i] = tmp[i];
	return nchosen;
}

// The tail every manifold builder shares: reduce the nscratch candidates in scratch to
// what fits (max_out, and max_manifold_points) and copy them to out. Returns how many.
template <typename T>
HOP_FORCE_INLINE int keep_manifold(contact_point<T> * out, int max_out, contact_point<T> * scratch, int nscratch) {
	const int cap = max_out < max_manifold_points ? max_out : max_manifold_points;
	const int kept = reduce_manifold(scratch, nscratch, cap);
	int written = 0;
	for (; written < kept && written < max_out; ++written)
		out[written] = scratch[written];
	return written;
}

// The manifold between one polytope shape pair, given the separating normal the existing
// narrowphase already computed. `n` runs from s2 toward s1 (partner → self), the
// convention a touch slot stores. Points are produced in the frame of `origin` (the
// mover's position) and returned in world space. Returns how many were written.
template <typename T, typename Q>
inline int clip_manifold(contact_point<T> * out, int max_out,
                         const shape<T, Q> * sh1, const mat3<Q> & R1, const vec3<T> & base1, int shape_index_1,
                         const shape<T, Q> * sh2, const mat3<Q> & R2, const vec3<T> & base2, int shape_index_2,
                         const vec3<T> & n, const vec3<T> & origin, T keep_gap, T epsilon) {
	using tr = scalar_traits<T>;
	if (max_out <= 0)
		return 0;
	vec3<T> neg_n;
	neg(neg_n, n);
	manifold_face<T> fa, fb;
	// s1's contacting face points at s2 (−n); s2's points at s1 (+n).
	if (!build_support_face(fa, sh1, R1, base1, neg_n, epsilon))
		return 0;
	if (!build_support_face(fb, sh2, R2, base2, n, epsilon))
		return 0;

	// Reference is whichever face is more nearly perpendicular to the contact normal —
	// clipping against the flatter of the two is what keeps an edge-on incident face
	// from collapsing the manifold to a point. The tie needs SLACK: two faces resting
	// against each other agree to ~1e-9, so a bare `>` picks its winner from the last
	// bits of the contact normal and the feature ids move every tick. Inside the slack
	// either face will do, so s1 takes it.
	const T align_a = dot(fa.normal, neg_n);
	const T align_b = dot(fb.normal, n);
	const bool ref_is_partner = align_b > align_a + tr::from_milli(1);
	const manifold_face<T> & ref = ref_is_partner ? fb : fa;
	const manifold_face<T> & inc = ref_is_partner ? fa : fb;

	clipped_point<T> clipped[manifold_face<T>::max_verts * 2];
	const int nclipped = clip_face_to_face(clipped, manifold_face<T>::max_verts * 2, ref, inc, epsilon);
	if (nclipped == 0)
		return 0;

	// The point normal always runs partner → self. ref.normal points OUT of the
	// reference body, so it already does when the reference is the partner, and needs
	// flipping when it is not.
	vec3<T> point_normal;
	if (ref_is_partner)
		point_normal.set(ref.normal);
	else
		neg(point_normal, ref.normal);

	contact_point<T> scratch[manifold_face<T>::max_verts * 2];
	int nscratch = 0;
	for (int i = 0; i < nclipped && nscratch < static_cast<int>(sizeof(scratch) / sizeof(scratch[0])); ++i) {
		const uint32_t id = manifold_feature_id(ref_is_partner, shape_index_1, shape_index_2,
		                                        ref.index, inc.index, clipped[i].inc_tag,
		                                        clipped[i].ref_tag);
		if (emit_against_face(scratch[nscratch], clipped[i].position, ref, point_normal,
		                      origin, keep_gap, id))
			++nscratch;
	}
	if (nscratch == 0)
		return 0;
	return keep_manifold(out, max_out, scratch, nscratch);
}

// The manifold between a polytope mover and a TRACEABLE — the path that matters for a
// game, because a corpse lies on level geometry and level geometry is a traceable shape
// on a solid. Fixing solid-vs-solid alone would not move it a millimetre.
//
// A traceable has no face polygon to clip against: a GoldSrc hull leaf is a plane set, a
// trimesh is a soup, a heightfield is a function. What every one of them DOES have is a
// segment trace, and that answers exactly the question the clip is asking — "is there
// surface under this corner of the box, and how far down". So each vertex of the mover's
// contacting face is probed straight down the contact normal onto the real geometry.
// Points over thin air find nothing and are dropped, which is what keeps a body
// overhanging a ledge from being held up by a manifold clipped to an infinite plane.
// Each surviving point carries the normal the probe actually hit, so a body lying across
// two differently-angled faces is described by both.
//
// The probe reads the REAL surface (a point trace), not the expanded hull the swept
// query resolves against, and those agree precisely for the bodies this is for: a
// rotating body is traced through hull 0 expanded by its own half-extents, so its face
// sits on the real surface when it rests. A body on one of the pre-expanded sized hulls
// is a player or a door — sweep_slide, positioned geometrically, and never a candidate
// for a manifold in the first place.
//
// `n` runs from the geometry toward the mover; `depth` only sets how far clear of the
// surface the probes start.
template <typename T, typename Q>
inline int manifold_for_traceable(contact_point<T> * out, int max_out,
                                  const vec3<T> & n, T depth,
                                  const shape<T, Q> * mover_shape, const mat3<Q> & mover_R,
                                  const vec3<T> & mover_base, int mover_shape_index,
                                  traceable<T, Q> * geom, const vec3<T> & geom_position,
                                  const mat3<Q> & geom_orientation, int geom_shape_index,
                                  const vec3<T> & origin, T margin, T epsilon,
                                  const trace_query & query) {
	using tr = scalar_traits<T>;
	if (!geom || max_out <= 0 || max_manifold_points <= 1)
		return 0;
	if (length_squared(n) <= T {})
		return 0;
	vec3<T> neg_n;
	neg(neg_n, n);
	vec3<T> witness[manifold_face<T>::max_verts];
	int witness_tag[manifold_face<T>::max_verts];
	int face_index = 0;
	const int nwitness = build_contact_witnesses(witness, manifold_face<T>::max_verts, witness_tag,
	                                             face_index, mover_shape, mover_R, mover_base, n, epsilon);
	if (nwitness < 2)
		return 0;  // not a face contact: one point is the honest answer

	const T keep_gap = margin + epsilon;
	// Start each probe clear of the surface even when the body has sunk into it, and
	// give it enough length to reach anything within the contact margin.
	T lift = keep_gap + epsilon;
	if (depth > T {})
		lift = lift + depth;
	const T span = lift + keep_gap;
	if (span <= T {})
		return 0;
	// Same surface, not a wall the corner happens to sit beside. A traceable partner
	// holds ONE touch slot, so a perpendicular face cannot be a point of this manifold
	// anyway; admitting it would only put a sideways row where a supporting one belongs.
	const T same_surface = tr::from_milli(700);  // within ~45 degrees of the contact normal

	// A probe that finds the same surface under `world_point` fills `hit`.
	collision<T, Q> hit;
	auto supported = [&](const vec3<T> & world_point) {
		segment<T> probe;
		vec3<T> up;
		mul(up, n, lift);
		add(probe.origin, world_point, up);
		mul(probe.direction, neg_n, span);
		hit.reset();
		geom->trace_segment(hit, geom_position, geom_orientation, probe, query);
		return hit.time < tr::one() && dot(hit.normal, n) >= same_surface;
	};
	contact_point<T> scratch[manifold_face<T>::max_verts * 2];
	int nscratch = 0;
	auto emit = [&](int inc_tag) {
		contact_point<T> & cp = scratch[nscratch++];
		// Distance travelled before the hit, less the lift, is the signed gap along the
		// contact normal: 0 resting on the surface, negative sunk into it.
		cp.separation = hit.time * span - lift;
		cp.impact.set(hit.point);
		cp.normal.set(hit.normal);
		cp.id = manifold_feature_id(/*ref_is_partner*/ true, mover_shape_index, geom_shape_index,
		                            face_index, 0, inc_tag, 0x3F);
	};
	vec3<T> world_vert[manifold_face<T>::max_verts];
	bool held[manifold_face<T>::max_verts];
	for (int i = 0; i < nwitness; ++i) {
		add(world_vert[i], witness[i], origin);
		held[i] = supported(world_vert[i]);
		if (held[i])
			emit(witness_tag[i]);
	}
	// A body overhanging a ledge rests on the ledge, not just on its corners still over
	// the surface: with those alone its weight sits past them and it tips off. Each edge
	// with one end held and one over the drop gets a point where it crosses the ledge,
	// found by bisection. A fixed count keeps it deterministic.
	const int nedges = nwitness == 2 ? 1 : nwitness;
	for (int e = 0; e < nedges; ++e) {
		const int i = e, j = (e + 1) % nwitness;
		if (held[i] == held[j])
			continue;
		vec3<T> in = held[i] ? world_vert[i] : world_vert[j];
		vec3<T> out_v = held[i] ? world_vert[j] : world_vert[i];
		bool found = false;
		collision<T, Q> best;
		for (int k = 0; k < 10; ++k) {
			vec3<T> mid;
			add(mid, in, out_v);
			mul(mid, tr::half());
			if (supported(mid)) {
				in = mid;
				best = hit;
				found = true;
			} else {
				out_v = mid;
			}
		}
		if (!found)
			continue;  // the ledge is at the held corner, which has its point
		hit = best;
		emit(0x40 | e);
	}
	if (nscratch == 0)
		return 0;
	return keep_manifold(out, max_out, scratch, nscratch);
}

// A capsule lying on its side against a polytope: the partner's face is the reference,
// and the mover contributes two standalone witnesses rather than a polygon, so they are
// TESTED against the reference face's side planes instead of clipped to it. A witness
// past the edge of the face has no support under it and is dropped, exactly as a clipped
// vertex would be.
template <typename T, typename Q>
inline int witnesses_against_face(contact_point<T> * out, int max_out,
                                  const shape<T, Q> * sh1, const mat3<Q> & R1, const vec3<T> & base1, int shape_index_1,
                                  const shape<T, Q> * sh2, const mat3<Q> & R2, const vec3<T> & base2, int shape_index_2,
                                  const vec3<T> & n, const vec3<T> & origin, T keep_gap, T epsilon) {
	if (max_out <= 0)
		return 0;
	vec3<T> witness[manifold_face<T>::max_verts];
	int witness_tag[manifold_face<T>::max_verts];
	int face_index = 0;
	const int nwitness = build_contact_witnesses(witness, manifold_face<T>::max_verts, witness_tag,
	                                             face_index, sh1, R1, base1, n, epsilon);
	if (nwitness < 2)
		return 0;
	manifold_face<T> ref;
	if (!build_support_face(ref, sh2, R2, base2, n, epsilon))
		return 0;

	// The reference face's side planes depend only on `ref`, so they are built once
	// rather than per witness. A witness outside any of them has no face under it.
	vec3<T> side[manifold_face<T>::max_verts];
	T side_limit[manifold_face<T>::max_verts];
	int nside = 0;
	for (int e = 0; e < ref.count; ++e) {
		const vec3<T> & p0 = ref.verts[e];
		const vec3<T> & p1 = ref.verts[(e + 1) % ref.count];
		vec3<T> edge;
		sub(edge, p1, p0);
		cross(side[nside], edge, ref.normal);
		if (!normalize_carefully(side[nside], epsilon))
			continue;  // degenerate edge: it constrains nothing
		side_limit[nside] = dot(side[nside], p0);
		++nside;
	}

	contact_point<T> scratch[manifold_face<T>::max_verts];
	int nscratch = 0;
	for (int i = 0; i < nwitness; ++i) {
		bool inside = true;
		for (int e = 0; e < nside && inside; ++e)
			inside = dot(side[e], witness[i]) - side_limit[e] <= keep_gap;
		if (!inside)
			continue;
		const uint32_t id = manifold_feature_id(/*ref_is_partner*/ true, shape_index_1,
		                                        shape_index_2, ref.index, face_index,
		                                        witness_tag[i], 0x3F);
		// ref.normal runs out of the partner, i.e. partner → self.
		if (emit_against_face(scratch[nscratch], witness[i], ref, ref.normal, origin,
		                      keep_gap, id))
			++nscratch;
	}
	if (nscratch < 2)
		return 0;  // one point is what the single-contact path already gives
	return keep_manifold(out, max_out, scratch, nscratch);
}

// Two capsules side by side touch in a line, and one point can't hold that: it lands at one
// tip, then the other, and the pair rocks on it until they have worked their way into each
// other. So a point at each end of the stretch they share, and one where they are closest,
// each with the gap there. At an angle the ends' gaps are wide and only the closest bears,
// so a pair goes from lying together to crossing without a jump. End on, or square across,
// it is one point, and this returns 0. `n` runs from b toward a.
template <typename T, typename Q>
inline int manifold_for_capsules(contact_point<T> * out, int max_out,
                                 const shape<T, Q> * sa, const mat3<Q> & Ra, const vec3<T> & base_a, int index_a,
                                 const shape<T, Q> * sb, const mat3<Q> & Rb, const vec3<T> & base_b, int index_b,
                                 const vec3<T> & n, const vec3<T> & origin, T epsilon) {
	if (max_out < 3)
		return 0;
	const auto & ca = sa->get_capsule();
	const auto & cb = sb->get_capsule();
	segment<T> a, b;
	mul(a.origin, Ra, ca.origin);
	add(a.origin, base_a);
	mul(a.direction, Ra, ca.direction);
	mul(b.origin, Rb, cb.origin);
	add(b.origin, base_b);
	mul(b.direction, Rb, cb.direction);
	T lo, hi;
	if (!shared_stretch(lo, hi, a, b, epsilon))
		return 0;
	const T radii = ca.radius + cb.radius;
	for (int i = 0; i < 3; ++i) {
		vec3<T> on_a, on_b, apart, off;
		if (i < 2) {
			mul(on_a, a.direction, i ? hi : lo);
			add(on_a, a.origin);
			project(on_b, b, on_a, true);
		} else {
			project(on_a, on_b, a, b, epsilon);
		}
		sub(apart, on_a, on_b);
		const T along = dot(apart, n); // not positive once one spine is through the other
		contact_point<T> & cp = out[i];
		cp.separation = (along > T {} ? length(apart) : along) - radii;
		cp.normal.set(n);
		mul(off, n, cb.radius);
		add(on_b, off);
		add(cp.impact, origin, on_b); // on b's surface
		cp.id = manifold_feature_id(/*ref_is_partner*/ true, index_a, index_b, 0, 0, i, 0x3F);
	}
	return 3;
}

// A manifold seen from the other side of its pair: the same points, normals reversed.
template <typename T>
inline void flip_manifold_normals(contact_point<T> * pts, int count) {
	for (int i = 0; i < count; ++i)
		neg(pts[i].normal);
}

// One shape pair of an already-canonicalized solid pair. `n` runs from b toward a, and
// every point returned carries that direction.
//
// Which shape is the REFERENCE follows from what the shapes are — a traceable can only
// be probed, a capsule can only offer witnesses — so each case is written once and the
// roles are swapped into it. That is what makes the result a function of the pair.
template <typename T, typename Q>
inline int manifold_for_shape_pair(contact_point<T> * out, int max_out, T depth,
                                   const shape<T, Q> * sa, const mat3<Q> & Ra, const vec3<T> & base_a, int index_a,
                                   const shape<T, Q> * sb, const mat3<Q> & Rb, const vec3<T> & base_b, int index_b,
                                   const vec3<T> & n, const vec3<T> & origin, T margin, T epsilon,
                                   const trace_query & query) {
	const shape_type ta = sa->get_type();
	const shape_type tb = sb->get_type();
	const T keep_gap = margin + epsilon;
	vec3<T> neg_n;
	neg(neg_n, n);

	// The probe hands back the surface normal it hit, which runs out of the geometry
	// toward the mover: already b -> a when the geometry is b, a -> b when it is a.
	// No type test on the mover: build_contact_witnesses is total over the shapes, and
	// manifold_for_traceable declines on fewer than two of them. A second copy of "which
	// shapes have witnesses" is what kept capsules off map geometry in the first place.
	if (tb == shape_type::traceable) {
		vec3<T> geom_origin;
		add(geom_origin, origin, base_b);
		return manifold_for_traceable(out, max_out, n, depth, sa, Ra, base_a, index_a,
		                              sb->get_traceable(), geom_origin, Rb, index_b,
		                              origin, margin, epsilon, query);
	}
	if (ta == shape_type::traceable) {
		vec3<T> geom_origin;
		add(geom_origin, origin, base_a);
		const int got = manifold_for_traceable(out, max_out, neg_n, depth, sb, Rb, base_b, index_b,
		                                       sa->get_traceable(), geom_origin, Ra, index_a,
		                                       origin, margin, epsilon, query);
		flip_manifold_normals(out, got);
		return got;
	}

	// clip_manifold breaks its reference tie toward its first argument, canonical here.
	if (is_polytope_shape(ta) && is_polytope_shape(tb))
		return clip_manifold(out, max_out, sa, Ra, base_a, index_a, sb, Rb, base_b, index_b,
		                     n, origin, keep_gap, epsilon);

	// A capsule has witnesses and no polygon, so a polytope brings the reference face
	// whichever side of the pair each is on.
	if (ta == shape_type::capsule && is_polytope_shape(tb))
		return witnesses_against_face(out, max_out, sa, Ra, base_a, index_a,
		                              sb, Rb, base_b, index_b, n, origin, keep_gap, epsilon);
	if (tb == shape_type::capsule && is_polytope_shape(ta)) {
		const int got = witnesses_against_face(out, max_out, sb, Rb, base_b, index_b,
		                                       sa, Ra, base_a, index_a, neg_n, origin, keep_gap, epsilon);
		flip_manifold_normals(out, got);
		return got;
	}
	if (ta == shape_type::capsule && tb == shape_type::capsule)
		return manifold_for_capsules(out, max_out, sa, Ra, base_a, index_a, sb, Rb, base_b, index_b,
		                             n, origin, epsilon);
	return 0;  // no face anywhere: one point is honest, and the caller already has it
}

// The manifold between two solids, given the single contact the existing narrowphase
// already found. Walks every shape pair of the two compound solids, clips each, and
// reduces the UNION — a compound body resting on two distinct shapes of one partner has
// to keep points from both, so reducing per shape pair and concatenating would not do.
// Returns 0 when it has nothing better to offer than the one contact it was given: a
// sphere, a capsule stood on its end, an empty clip. Those are not failures — see the
// rolling-resistance and capsule paths, which handle the shapes a manifold genuinely
// cannot help.
//
// THE PAIR DECIDES, NOT THE CALLER: the two solids are ordered by their stable solve
// ids and everything downstream is written in terms of that order, so both bodies of a
// contact get one answer rather than two. A caller whose own solid sorts second gets the
// same points back with the normals reversed, which is what its touch slot stores.
template <typename T, typename Q>
inline int manifold_for_solids(contact_point<T> * out, int max_out, const collision<T, Q> & col,
                               solid<T, Q> * s1, solid<T, Q> * s2, T margin, T epsilon,
                               const trace_query & query = default_trace_query) {
	if (!s1 || !s2 || max_out <= 0)
		return 0;
	// With one point per partner there is nothing to clip and nothing to reduce; the
	// caller's single-contact path reproduces the pre-manifold behaviour exactly.
	if (max_manifold_points <= 1)
		return 0;
	if (length_squared(col.normal) <= T {})
		return 0;
	// KNOWN LIMITATION, measured and deliberate: a stack of DYNAMIC bodies resting on
	// each other walks itself apart over ten to twenty seconds where a single-point
	// contact held it. Four rows under a body let it settle anywhere within the slop
	// band rather than flat — a 0.2 m box on a 1 mm slop rests up to 0.01 rad off level
	// — and that tilt is a ramp for whatever is stacked above. The load creeps down it,
	// and because the creep is a ROLL about alternating edges the contact never slips,
	// so friction (tested to mu = 50) has nothing to oppose.
	//
	// Restricting manifolds to immovable partners does NOT avoid it, which is worth
	// recording because it is the obvious thing to try. Mixing a manifold under a body
	// with a single point above it is WORSE than either alone: the single point is
	// support()-derived, and support() on a body whose contact normal is no longer an
	// exact axis snaps to a CORNER, so the moment the lower body acquires any tilt at
	// all the contact above it gains a lever arm it does not have and the pair runs
	// away faster. A single point at the face centre looks stable only because it
	// cannot torque anything at all.
	//
	// Nothing in WizardWars is exposed to this: a ragdoll's bones and a gib both carry
	// collision_mask = WORLD and nothing else, so they only ever rest on static
	// geometry, where the manifold is an unambiguous win. Holding a multi-point contact
	// between two free bodies steady wants the solver to carry its load split across
	// ticks — warm-started impulse application, or a block solve for the manifold — and
	// that is a project of its own. tests/test_manifold.cpp reports the stack rather than
	// asserting on it, so the day it is fixed the number moves in plain sight.

	const bool flip = s2->get_solve_id() < s1->get_solve_id();
	solid<T, Q> * a = flip ? s2 : s1;
	solid<T, Q> * b = flip ? s1 : s2;
	vec3<T> n;  // b -> a for everything below, whichever of them the caller is
	if (flip)
		neg(n, col.normal);
	else
		n.set(col.normal);

	const auto & shapes_a = a->get_shapes();
	const auto & shapes_b = b->get_shapes();
	const int na = static_cast<int>(shapes_a.size());
	const int nb = static_cast<int>(shapes_b.size());
	if (na == 0 || nb == 0)
		return 0;

	// Everything is built relative to a's position so support magnitudes stay
	// shape-local; world coordinates here would put a fixed16 dot product out of range
	// the moment the body is any distance from the origin.
	const vec3<T> & origin = a->get_position();
	vec3<T> rel;
	sub(rel, b->get_position(), origin);

	constexpr int scratch_cap = max_manifold_points * 4;
	contact_point<T> scratch[scratch_cap];
	contact_point<T> pts[max_manifold_points];  // per shape pair; hoisted, not rebuilt per j
	int nscratch = 0;

	for (int i = 0; i < na && nscratch < scratch_cap; ++i) {
		const shape<T, Q> * sa = shapes_a[i].get();
		if (sa->get_type() == shape_type::sphere)
			continue;  // one point however it is asked; nothing to clip
		mat3<Q> Ra;
		world_rotation(Ra, a, sa);
		vec3<T> base_a;
		mul(base_a, a->get_orientation(), sa->get_local_position());
		for (int j = 0; j < nb && nscratch < scratch_cap; ++j) {
			const shape<T, Q> * sb = shapes_b[j].get();
			if (sb->get_type() == shape_type::sphere)
				continue;
			mat3<Q> Rb;
			world_rotation(Rb, b, sb);
			vec3<T> base_b;
			mul(base_b, b->get_orientation(), sb->get_local_position());
			add(base_b, rel);
			const int got = manifold_for_shape_pair(pts, max_manifold_points, col.depth,
			                                        sa, Ra, base_a, i, sb, Rb, base_b, j,
			                                        n, origin, margin, epsilon, query);
			for (int k = 0; k < got && nscratch < scratch_cap; ++k)
				scratch[nscratch++] = pts[k];
		}
	}
	if (nscratch == 0)
		return 0;
	const int kept = keep_manifold(out, max_out, scratch, nscratch);
	if (flip)
		flip_manifold_normals(out, kept);
	return kept;
}

// How shapes on the SAME solid that report the same hit time are folded together.
//
// average — blend their normals. What the contact solver wants: at a corner or a
//   seam between two co-located shapes, the direction that separates the pair is
//   genuinely between the two faces, and resolving along either one alone would
//   drive the body along the other.
//
// deepest — keep the single deepest contact, unblended. What an overlap QUERY
//   wants: the caller is handed one contact and needs it to describe a REAL
//   surface, because it will resolve a position against that (normal, point,
//   depth) triple. A blend describes no surface at all — a body resting on a
//   compound solid's floor while its wall overlaps reports a 45° normal that is
//   neither, so a caller classifying the contact ("is this a floor I stand on or
//   a wall pushing me?") gets an answer belonging to neither shape. Blending also
//   leaves point/depth on whichever shape was adopted first, so the triple is not
//   even self-consistent. Ordering by depth is what makes it deterministic: the
//   deepest overlap is the one that has to be resolved first anyway.
enum class intra_merge { average, deepest };

// Intra-shape merge used by test_segment and test_solid. Unlike merge_collision
// (inter-solid), equal-time hits are folded per `mode` above rather than always
// being averaged. `modify_scope` is held across the per-pair loop and gates
// whether trigger_scope bits accumulate.
template <typename T, typename Q>
void merge_intra_pair(collision<T, Q> & result, const collision<T, Q> & col, T epsilon, bool & modify_scope,
                      intra_merge mode = intra_merge::average) {
	using tr = scalar_traits<T>;
	int trigger_scope = result.trigger_scope;
	if (col.time < tr::one()) {
		if (col.time < result.time) {
			result.set(col);
		} else if (result.time == col.time) {
			if (mode == intra_merge::deepest) {
				// Strictly greater, so the first shape at a given depth wins and the
				// walk order (not float noise) decides ties.
				if (col.depth > result.depth)
					result.set(col);
			} else {
				add(result.normal, col.normal);
				if (!normalize_carefully(result.normal, epsilon))
					result.set(col);
			}
		}
		modify_scope |= (col.time == T {});
	}
	result.trigger_scope = modify_scope ? (trigger_scope | col.trigger_scope) : trigger_scope;
}

template <typename T, typename Q>
void test_segment(collision<T, Q> & result, const segment<T> & seg, solid<T, Q> * s, T epsilon,
                  const trace_query & query = default_trace_query) {
	using tr = scalar_traits<T>;
	collision<T, Q> col;
	col.collider = s;
	const T one = tr::one();

	auto & shapes = s->get_shapes();
	int n = static_cast<int>(shapes.size());
	bool modify_scope = false;
	// Accumulated across this solid's shapes -- the segment began inside the SOLID if it
	// began inside any of them. Held locally rather than read back out of `result`: callers
	// reuse one collision across solids and restore only `time`, so ORing the incoming value
	// made the flag sticky from one solid to the next.
	bool began_inside = false;

	const mat3<Q> identity_m;
	// Loop-invariant: whether the solid itself turns. Hoisted so the common all-identity
	// case skips a matrix multiply per shape.
	const bool solid_oriented = s->is_oriented();

	for (int i = 0; i < n; ++i) {
		auto * sh = shapes[i].get();

		// Place the shape: its world rotation is solid_orientation · local_rotation, and
		// its frame origin is solid_position + solid_orientation · local_position. Every
		// primitive below traces against geometry in that frame, so the segment is carried
		// in and the hit carried back out. A world-space copy of the geometry would
		// silently answer for the UNROTATED shape, leaving a yawed box/capsule/convex
		// invisible to rays and point queries.
		mat3<Q> R;
		vec3<T> base;
		if (solid_oriented) {
			world_rotation(R, s, sh);
			vec3<T> roff;
			mul(roff, s->get_orientation(), sh->get_local_position());
			add(base, s->get_position(), roff);
		} else {
			R.set(sh->get_local_rotation());
			add(base, s->get_position(), sh->get_local_position());
		}
		const bool oriented = (solid_oriented || sh->is_rotated()) && R != identity_m;

		// Segment in the shape's own frame. Unrotated this is just the translation, which
		// is why there is one code path here and not two: R == I makes the rotations below
		// the identity, and a separate translate-only arm would rotate local_position by
		// nothing at all — wrong for a turning solid whose shape counter-rotates.
		segment<T> lseg;
		vec3<T> rel;
		sub(rel, seg.origin, base);
		if (oriented) {
			mat3<Q> rt;
			transpose(rt, R);
			mul(lseg.origin, rt, rel);
			mul(lseg.direction, rt, seg.direction);
		} else {
			lseg.origin.set(rel);
			lseg.direction.set(seg.direction);
		}

		// Traceables take the world segment plus their frame, so they need no carry-back.
		bool in_shape_frame = true;

		// Each primitive returns a miss as time == one, but a TRACEABLE may write nothing
		// at all when it misses. `col` is reused across shapes, so without this reset a
		// previous shape's (already world-space) hit would survive into the carry-back
		// below and be transformed a second time.
		col.time = one;
		col.started_inside = false;

		switch (sh->get_type()) {
		case shape_type::box:
			trace_aa_box(col, lseg, sh->get_box());
			break;
		case shape_type::sphere:
			trace_sphere(col, lseg, sh->get_sphere(), epsilon);
			break;
		case shape_type::capsule:
			trace_capsule(col, lseg, sh->get_capsule(), epsilon);
			break;
		case shape_type::convex_solid:
			trace_convex_solid(col, lseg, sh->get_convex_solid(), epsilon);
			break;
		case shape_type::traceable:
			sh->get_traceable()->trace_segment(col, base, R, seg, query);
			in_shape_frame = false;
			modify_scope = true;
			break;
		}

		// Carry the hit back out of the shape's frame. time and depth are invariant
		// under a rigid transform; the contact point and normal are not.
		if (in_shape_frame && col.time < one) {
			if (oriented) {
				vec3<T> wp, wn;
				mul(wp, R, col.point);
				col.point.set(wp);
				mul(wn, R, col.normal);
				col.normal.set(wn);
			}
			add(col.point, base);
		}

		// Segment traces have no Minkowski expansion: impact == point
		if (col.time < one)
			col.impact.set(col.point);

		// Trigger zones: OR collidee's trigger bits into the result on static
		// overlap (t == 0). Lets callers tag a solid as a damage zone / volume
		// and read which zones a trace ended up inside via result.trigger_scope.
		if (col.time == T {})
			col.trigger_scope |= s->get_trigger_scope();

		began_inside = began_inside || col.started_inside;
		merge_intra_pair(result, col, epsilon, modify_scope);
		result.started_inside = began_inside;
	}
}

// `margin` inflates both solids' shapes (Minkowski-grows the contact boundary by
// that distance), so a swept/overlap test reports contact when the true surfaces
// are within `margin` rather than only on touch. Used by speculative-contacts
// discovery to enumerate near-resting contacts the bare swept query misses; the
// caller recovers the true signed gap as (margin − reported depth). Default 0 =
// exact shapes, the behaviour every existing caller relies on.
//
// `mode` picks how equal-time hits on s2's several shapes fold together — see
// intra_merge. The default (average) is what the solver has always got; an
// overlap/rest QUERY should pass `deepest` so its one reported contact is a real
// surface rather than a blend of two.
// `discovery` is speculative margin-shell discovery, which keeps reporting tangent and
// near contacts (see trace_sphere's `exact`). Everything else (sweep_slide, public
// queries) is an exact swept query. An explicit flag rather than `margin > 0`, so a
// speculative_margin of 0 doesn't silently switch speculative bodies to the exact path.
template <typename T, typename Q>
void test_solid(collision<T, Q> & result, solid<T, Q> * s1, const segment<T> & seg, solid<T, Q> * s2, T epsilon, T margin = T {}, bool use_gjk = true,
                intra_merge mode = intra_merge::average, bool discovery = false,
                const trace_query & query = default_trace_query, contact_list<T, Q> * extras = nullptr) {
	using tr = scalar_traits<T>;
	collision<T, Q> col;
	col.collider = s2;
	// A traceable's answer: out[0] into `col` (keeping who is who), and when s2 owns
	// the traceable, its other surfaces into `extras`. Each traceable branch declares
	// its own `out` array: hoisted here, every pair (traceable or not) would pay to
	// zero-construct nine collisions on every call.
	auto take = [&](collision<T, Q> * out, int n, bool keep_rest) {
		solid<T, Q> * collider = col.collider;
		solid<T, Q> * collidee = col.collidee;
		if (n > 0) {
			col = out[0];
		} else {
			col.time = tr::one();
			col.depth = T {};
		}
		col.collider = collider;
		col.collidee = collidee;
		for (int k = 1; keep_rest && k < n && extras->count < contact_list<T, Q>::capacity; ++k) {
			out[k].collider = s2;
			out[k].collidee = nullptr;
			extras->items[extras->count++] = out[k];
		}
	};
	const T one = tr::one();
	T zero_val {};

	// Inflate a Minkowski AABB / convex by the margin (no-op when margin == 0, so
	// the exact-shape fast path is unaffected). Combined-radius pairs (sphere,
	// capsule) add the margin to their radius directly at the call site.
	auto inflate_box = [&](aa_box<T> & b) {
		if (margin > zero_val)
			grow(b, margin);
	};
	auto inflate_planes = [&](convex_solid<T> & c) {
		if (margin > zero_val)
			for (auto & p : c.planes)
				p.distance = p.distance + margin;
	};

	const bool exact = !discovery;

	// Squared segment length is invariant across all shape pairs in this call;
	// hoist it for the sphere/sphere fast reject below.
	T dir_sq = length_squared(seg.direction);

	// Conservative whole-solid swept-AABB reject. Re-anchor s1's bound at the trace's
	// true start (seg.origin advances past committed position_ while sub-stepping),
	// sweep it along the motion, grow by the contact margin, and skip the per-shape
	// dispatch if it still can't reach s2's bound — AABB overlap is necessary for any
	// shape contact. The only cheap reject the box/capsule/convex/oriented pairs get
	// (sphere/sphere keeps its own tighter AM-GM reject below for what this lets
	// through); skips ~56% of box and ~41% of capsule pair-tests on the stress scenes.
	{
		aa_box<T> swept;
		vec3<T> off;
		sub(off, seg.origin, s1->get_position());
		add(swept, s1->get_world_bound(), off);  // re-anchor at the trace start
		const vec3<T> & mv = seg.direction;
		const T g = margin + epsilon;            // contact margin (speculative discovery) + slop
		for (int a = 0; a < 3; ++a) {
			if (mv[a] < zero_val) swept.mins[a] += mv[a]; else swept.maxs[a] += mv[a];
			swept.mins[a] -= g;
			swept.maxs[a] += g;
		}
		if (!test_intersection(swept, s2->get_world_bound()))
			return;
	}

	auto & shapes1 = s1->get_shapes();
	auto & shapes2 = s2->get_shapes();
	int n1 = static_cast<int>(shapes1.size());
	int n2 = static_cast<int>(shapes2.size());
	bool modify_scope = false;

	for (int i = 0; i < n1; ++i) {
		auto * sh1 = shapes1[i].get();
		for (int j = 0; j < n2; ++j) {
			auto * sh2 = shapes2[j].get();
			modify_scope = false;

			const vec3<T> & lp1 = sh1->get_local_position();
			const vec3<T> & lp2 = sh2->get_local_position();
			vec3<T> lp_delta;
			sub(lp_delta, lp2, lp1);

			// Traceable paths route through the traceable callback regardless of
			// the other side's primitive type, so dispatch on traceable-ness first.
			if (sh1->get_type() == shape_type::traceable) {
				segment<T> iseg;
				vec3<T> roff;
				mul(roff, s2->get_orientation(), lp2);
				add(iseg.origin, s2->get_position(), roff);
				mul(iseg.direction, seg.direction, -tr::one());
				mat3<Q> R;
				world_rotation(R, s1, sh1);
				vec3<T> tr_origin;
				mul(roff, s1->get_orientation(), lp1);
				add(tr_origin, seg.origin, roff);
				collision<T, Q> out[1];
				take(out, sh1->get_traceable()->trace_solid(out, 1, s2, tr_origin, R, iseg, margin, query), false);
				col.invert();
				sub(iseg.origin, col.point);
				add(col.point, seg.origin, iseg.origin);
				modify_scope = true;
			} else if (sh2->get_type() == shape_type::traceable) {
				mat3<Q> R;
				world_rotation(R, s2, sh2);
				vec3<T> tr_origin, roff;
				mul(roff, s2->get_orientation(), lp2);
				add(tr_origin, s2->get_position(), roff);
				const int room = extras ? contact_list<T, Q>::capacity - extras->count : 0;
				collision<T, Q> out[1 + contact_list<T, Q>::capacity];
				take(out, sh2->get_traceable()->trace_solid(out, 1 + room, s1, tr_origin, R, seg, margin, query), room > 0);
				modify_scope = true;
			}
			// Accurate sweep for the rounded×polytope pairs (one decision, not a guard
			// pasted into each branch). trace_pair_gjk handles every pair
			// gjk_eligible_pair names, so the eligible set is named once here.
			// It declines (returns false) on deep core penetration, and
			// is skipped when narrowphase is set cheap; either way we fall through to
			// the per-pair fallback chain below.
			else if (use_gjk && gjk_eligible_pair(sh1->get_type(), sh2->get_type())
			         && trace_pair_gjk(col, seg, s1, s2, sh1, sh2, lp1, lp2, margin, epsilon, discovery)) {
				// handled by GJK
			}
			// Oriented pairs. Everything below this point is axis-aligned Minkowski math
			// that ignores orientation, so a rotated pair is routed to a frame-aware path
			// by CATEGORY rather than by a guard pasted onto individual branches:
			//   polytope×polytope → Minkowski-CSO sweep
			//   rounded×polytope  → the plane-inflation backstop GJK falls through to,
			//                       with a box materialised as six planes like any other
			//                       polytope, so a sphere deep inside a yawed box reports
			//                       as its surface shell does)
			// Identity pairs skip all of it and take the cheaper exact AA paths. The type
			// tests come first so an unrotated pair never pays for pair_is_oriented.
			else if (is_polytope_shape(sh1->get_type()) && is_polytope_shape(sh2->get_type())
			         && pair_is_oriented(s1, s2, sh1, sh2)) {
				trace_pair_oriented_polytope(col, seg, s1, s2, sh1, sh2, lp1, lp2, margin, epsilon, discovery);
			}
			// Rounded×polytope that GJK did not take: a convex_solid always goes through
			// the plane-inflation sweep (rotated or not); a box only when the pair is
			// rotated, as the axis-aligned box paths below are exact for the rest.
			else if (gjk_eligible_pair(sh1->get_type(), sh2->get_type())
			           && (sh1->get_type() == shape_type::convex_solid || sh2->get_type() == shape_type::convex_solid
			               || pair_is_oriented(s1, s2, sh1, sh2))) {
				if (is_rounded_shape(sh1->get_type()))
					trace_rounded_convex_forward(col, seg, s1, s2, sh1, sh2, lp1, lp2, margin, epsilon);
				else
					trace_rounded_convex_inverted(col, seg, s1, s2, sh1, sh2, lp1, lp2, margin, epsilon);
			}
			// Rounded×rounded with something turned: the branches below read a capsule's
			// spine in its own frame, so a tilted capsule was traced as if upright.
			else if (rounded_pair_needs_orientation(s1, s2, sh1, sh2)) {
				trace_pair_oriented_rounded(col, seg, s1, s2, sh1, sh2, margin, epsilon, exact);
			}
			// AABox vs *
			else if (sh1->get_type() == shape_type::box && sh2->get_type() == shape_type::box) {
				aa_box<T> box;
				box.set(sh2->get_box());
				add(box, s2->get_position());
				add(box, lp_delta);
				sub(box.maxs, sh1->get_box().mins);
				sub(box.mins, sh1->get_box().maxs);
				inflate_box(box);
				trace_aa_box(col, seg, box);
			} else if (sh1->get_type() == shape_type::box && sh2->get_type() == shape_type::sphere) {
				aa_box<T> box;
				find_bounding_box(box, sh2->get_sphere());
				add(box, s2->get_position());
				add(box, lp_delta);
				sub(box.maxs, sh1->get_box().mins);
				sub(box.mins, sh1->get_box().maxs);
				inflate_box(box);
				trace_aa_box(col, seg, box);
			} else if (sh1->get_type() == shape_type::box && sh2->get_type() == shape_type::capsule) {
				aa_box<T> box;
				sh2->get_bound(box);
				add(box, s2->get_position());
				add(box, lp_delta);
				sub(box.maxs, sh1->get_box().mins);
				sub(box.mins, sh1->get_box().maxs);
				inflate_box(box);
				trace_aa_box(col, seg, box);
			} else if (sh1->get_type() == shape_type::box && sh2->get_type() == shape_type::convex_solid) {
				vec3<T> half;
				sub(half, sh1->get_box().maxs, sh1->get_box().mins);
				mul(half, tr::half());
				HOP_THREAD_LOCAL convex_solid<T> cs;
				build_convex_box_minkowski(cs, sh2->get_convex_solid(), half);
				vec3<T> sh1_offset;
				add(sh1_offset, sh1->get_box().mins, sh1->get_box().maxs);
				mul(sh1_offset, tr::half());
				add(sh1_offset, lp1);
				inflate_planes(cs);
				trace_forward_convex(col, seg, s2->get_position(), lp2, cs, sh1_offset, epsilon);
			}
			// Sphere vs *
			else if (sh1->get_type() == shape_type::sphere && sh2->get_type() == shape_type::box) {
				aa_box<T> box1;
				find_bounding_box(box1, sh1->get_sphere());
				aa_box<T> box;
				box.set(sh2->get_box());
				add(box, s2->get_position());
				add(box, lp_delta);
				sub(box.maxs, box1.mins);
				sub(box.mins, box1.maxs);
				inflate_box(box);
				trace_aa_box(col, seg, box);
			} else if (sh1->get_type() == shape_type::sphere && sh2->get_type() == shape_type::sphere) {
				vec3<T> origin;
				origin.set(s2->get_position());
				add(origin, lp_delta);
				sub(origin, sh1->get_sphere().origin);
				add(origin, sh2->get_sphere().origin);
				T r_sum = sh1->get_sphere().radius + sh2->get_sphere().radius + margin;
				// Fast reject: if start-position centers are too far apart for the
				// swept sphere to ever reach the target sphere this tick, skip the
				// quadratic root solve. Conservative no-sqrt bound:
				//   2·(r_sum² + |dir|²) ≥ (r_sum + |dir|)²   (AM-GM)
				// — looser than the sqrt-form by a factor of ≤2 but free.
				vec3<T> diff;
				sub(diff, seg.origin, origin);
				T limit = (r_sum * r_sum + dir_sq) * tr::two();
				if (length_squared(diff) > limit) {
					col.time = one;  // explicit miss; merge below leaves result untouched
				} else {
					sphere<T> sph;
					sph.set(origin, r_sum);
					trace_sphere(col, seg, sph, epsilon, exact);
				}
			} else if (sh1->get_type() == shape_type::sphere && sh2->get_type() == shape_type::capsule) {
				vec3<T> origin;
				origin.set(s2->get_position());
				add(origin, lp_delta);
				sub(origin, sh1->get_sphere().origin);
				add(origin, sh2->get_capsule().origin);
				capsule<T> cap;
				cap.set(origin, sh2->get_capsule().direction, sh2->get_capsule().radius + sh1->get_sphere().radius + margin);
				trace_capsule(col, seg, cap, epsilon, exact);
			}
			// Capsule vs *
			else if (sh1->get_type() == shape_type::capsule && sh2->get_type() == shape_type::box) {
				aa_box<T> box1;
				sh1->get_bound(box1);
				aa_box<T> box;
				box.set(sh2->get_box());
				add(box, s2->get_position());
				add(box, lp_delta);
				sub(box.maxs, box1.mins);
				sub(box.mins, box1.maxs);
				inflate_box(box);
				trace_aa_box(col, seg, box);
			} else if (sh1->get_type() == shape_type::capsule && sh2->get_type() == shape_type::sphere) {
				vec3<T> origin;
				origin.set(s2->get_position());
				add(origin, lp_delta);
				sub(origin, sh1->get_capsule().origin);
				add(origin, sh2->get_sphere().origin);
				vec3<T> dir;
				dir.set(sh1->get_capsule().direction);
				neg(dir);
				capsule<T> cap;
				cap.set(origin, dir, sh1->get_capsule().radius + sh2->get_sphere().radius + margin);
				trace_capsule(col, seg, cap, epsilon, exact);
			} else if (sh1->get_type() == shape_type::capsule && sh2->get_type() == shape_type::capsule) {
				vec3<T> base;
				base.set(s2->get_position());
				add(base, lp_delta);
				sub(base, sh1->get_capsule().origin);
				add(base, sh2->get_capsule().origin);
				trace_capsule_capsule(col,
				                      seg,
				                      base,
				                      sh1->get_capsule().direction,
				                      sh2->get_capsule().direction,
				                      sh1->get_capsule().radius + sh2->get_capsule().radius + margin,
				                      epsilon,
				                      exact);
			}
			else if (sh1->get_type() == shape_type::convex_solid && sh2->get_type() == shape_type::box) {
				vec3<T> half;
				sub(half, sh2->get_box().maxs, sh2->get_box().mins);
				mul(half, tr::half());
				HOP_THREAD_LOCAL convex_solid<T> cs;
				build_convex_box_minkowski(cs, sh1->get_convex_solid(), half);
				vec3<T> sh2_offset;
				add(sh2_offset, sh2->get_box().mins, sh2->get_box().maxs);
				mul(sh2_offset, tr::half());
				inflate_planes(cs);
				trace_inverted_convex(col, seg, s1->get_position(), s2->get_position(), lp_delta, cs, sh2_offset, epsilon);
			}
			// Minkowski difference sh2 ⊕ (-sh1) — locus of (sh1.pos - sh2.pos) at
			// which the shapes overlap. Bounded by two plane families:
			//   sh2's faces (n, d) inflated to (n, d + sup(sh1, -n))
			//   sh1's faces (n, d) contributed as (-n, d + sup(sh2, -n))
			// Both families are required: omitting the second leaves the polytope
			// unbounded along sh1's face normals, the same false-positive static
			// overlap that box-vs-convex hits without its axis planes.
			else if (sh1->get_type() == shape_type::convex_solid && sh2->get_type() == shape_type::convex_solid) {
				HOP_THREAD_LOCAL convex_solid<T> cs;
				build_convex_convex_minkowski(cs, sh1->get_convex_solid(), sh2->get_convex_solid());
				inflate_planes(cs);
				trace_forward_convex(col, seg, s2->get_position(), lp2, cs, lp1, epsilon);
			}

			// Compute impact point for solid traces.
			// col.point represents s1's center at impact time; sh1's world contact
			// surface is offset from that by sh1's local_position + support(shape, -normal).
			// support() is in sh1's own (un-rotated) frame, so when sh1 carries a
			// world rotation R1 = orientation·local_rotation we must rotate the support
			// query in (R1ᵀ·−n) and the result back (R1·support), and rotate lp1 by the
			// solid orientation. The identity case is bit-identical to the plain offset.
			// (Correct impact feeds the contact solver's lever arm; the oriented GJK
			// pairs need the same rotation — handled here in one place.)
			// A contact point taken from s1's support along -n is degenerate whenever the
			// contact lies on a FACE: the support direction is perpendicular to that face's
			// own axes, so the tangential position is unrecoverable and the point collapses
			// to the face centre. On a blade contacted 1.7 out along its length that put the
			// contact at the hub, which collapses the lever arm from 1.7 to the blade's
			// half-thickness — and with it the ω×r that solve_contacts builds its restitution
			// target from, so a 136 m/s strike resolved as a resting overlap.
			//
			// A rounded shape has no such degeneracy: its support along any direction is a
			// single point. So whenever the polytope is the one being traced and the partner
			// is rounded, the contact point comes from the partner instead.
			//
			// A capsule is only half rounded: hit on its side, its support is a tie between
			// the two ends, and the point landed on a tip. Against a sphere the sphere has
			// the point; against a capsule it is where the two spines are closest.
			if (col.time < one && sh1->get_type() == shape_type::capsule && sh2->get_type() == shape_type::capsule) {
				capsule_pair_contact_point(s1, sh1, col.point, s2, sh2, col.normal, epsilon, col.impact);
			} else if (col.time < one && sh1->get_type() != shape_type::traceable
			           && sh2->get_type() != shape_type::traceable
			           && ((!is_rounded_shape(sh1->get_type()) && is_rounded_shape(sh2->get_type()))
			               || (sh1->get_type() == shape_type::capsule && sh2->get_type() == shape_type::sphere))) {
				rounded_contact_point(s2, sh2, lp2, col.normal, col.impact);
			} else if (col.time < one && sh1->get_type() != shape_type::traceable && sh2->get_type() != shape_type::traceable) {
				mat3<Q> R1;
				const bool rotated = shape_world_rotation(R1, s1, sh1);
				vec3<T> sup;
				vec3<T> neg_n;
				neg(neg_n, col.normal);
				if (!rotated) {
					support(sup, *sh1, neg_n);
					add(col.impact, col.point, sup);
					add(col.impact, lp1);
				} else {
					mat3<Q> R1t;
					transpose(R1t, R1);
					vec3<T> ld, ls;
					mul(ld, R1t, neg_n);
					support(ls, *sh1, ld);
					mul(sup, R1, ls);
					add(col.impact, col.point, sup);
					vec3<T> roff;
					mul(roff, s1->get_orientation(), lp1);
					add(col.impact, roff);
				}
			}
			// For a traceable pair, trace_solid is responsible for filling col.impact
			// with the world contact point on its surface (see the traceable contract
			// in traceable.h). We must NOT overwrite it with col.point (the mover's
			// origin at impact) — that breaks lever-arm math (kinematic carry / angular
			// response) for anything resting on or pushed by a trimesh/heightfield.

			// Per-pair reset of col.trigger_scope so stale bits from a previous
			// shape pair don't leak in. Then OR collidee's trigger bits on
			// static overlap. Works for primitive AND traceable pairs so
			// trimesh trigger volumes report the same way as primitive ones.
			col.trigger_scope = 0;
			if (col.time == zero_val)
				col.trigger_scope = s2->get_trigger_scope();

			merge_intra_pair(result, col, epsilon, modify_scope, mode);
		}
	}
}

// Fold a per-pair `col` into the running `result`. Earlier hits replace;
// equal-time hits average normals when `average_normals` is on. trigger_scope
// bits OR in regardless of whether `col` is the closer hit — `result.set(col)`
// would overwrite trigger_scope, so we save/restore it around the merge.
// `unblended_normal` (optional) receives the contact's first/earliest collider's
// true normal. result.normal can become a blend of several equal-time colliders'
// normals when average_normals is on, but result.collider/.depth/.point stay the
// first collider's; this hands callers (the contact solver) that collider's
// un-blended normal so they can resolve along the true pair direction without
// re-testing. Kept in lockstep with result.collider — set on every result.set(col).
template <typename T, typename Q>
void merge_collision(collision<T, Q> & result, const collision<T, Q> & col, T epsilon, bool average_normals,
                     vec3<T> * unblended_normal = nullptr) {
	using tr = scalar_traits<T>;
	int trigger_scope = result.trigger_scope;
	// Adopt col as the contact and, in lockstep, capture its un-blended normal —
	// keeps the out-param tracking exactly the result.set(col) paths.
	auto adopt = [&] {
		result.set(col);
		if (unblended_normal)
			unblended_normal->set(col.normal);
	};
	if (col.time < tr::one()) {
		if (col.time < result.time) {
			adopt();
		} else if (average_normals && result.time == col.time) {
			add(result.normal, col.normal);
			if (!normalize_carefully(result.normal, epsilon))
				adopt();
		}
	}
	result.trigger_scope = trigger_scope | col.trigger_scope;
}

} // namespace hop
