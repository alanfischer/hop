#pragma once

#include <cstdint>
#include <hop/fwd.h>
#include <hop/math/support.h>
#include <utility>

// How many contact points one touch slot's manifold can hold. Four is the standard
// choice: a box resting on a face has four corners under it, and three already hold a
// plane, so this is the point at which more buys nothing. It is a compile-time constant
// because a touch slot embeds the array — 12 slots per solid, and hop runs on targets
// where that footprint is not free. Setting it to 1 restores the pre-manifold BEHAVIOUR
// exactly — one contact per partner — which test_manifold holds to by compiling itself
// twice. The footprint comes back to within 16 bytes a slot rather than exactly: a point
// still carries the feature id a single contact has no use for.
#ifndef HOP_MAX_MANIFOLD_POINTS
#define HOP_MAX_MANIFOLD_POINTS 4
#endif

namespace hop {

inline constexpr int max_manifold_points = HOP_MAX_MANIFOLD_POINTS;
static_assert(max_manifold_points >= 1 && max_manifold_points <= 8,
              "HOP_MAX_MANIFOLD_POINTS must be in [1, 8]");

// The feature ID of a body's core: the one contact point that is not on its surface but at
// its middle, there only to keep that from passing through an immovable partner. It limits
// how far the body comes and does nothing else: no bounce, no friction, no turning.
inline constexpr uint32_t core_point_id = 0xFFFFFFFFu;

// One point of a contact manifold, in the form the discovery pass hands the touch
// cache. Each point carries its OWN normal and its OWN signed gap — that is what lets
// four rows under a box see four different gaps and level it, where one row can only
// rock it. `id` is the feature ID; see manifold_feature_id for the contract.
template <typename T> struct contact_point {
	vec3<T> impact;      // world contact point on the partner's surface
	vec3<T> normal;      // partner -> self, this point's own separating direction
	T separation {};     // signed gap along normal: 0 touching, <0 penetrating
	uint32_t id = 0;     // feature ID; the warm-start key across ticks
};

// What one reported contact means. Two kinds of query fill these in, and they agree on all
// of them but `impact`, which is worth saying plainly because the fields are easy to read
// as more independent than they are:
//
//   test_segment  — a ray or a point (a zero-length segment) against a solid.
//   test_solid    — a solid swept along a segment against another solid.
//
// `time`   fraction of the segment at which the contact happens.
//          one() = no contact at all; everything below only means something when it is
//          less than that. 0 = the contact is AT the segment's start, which is two
//          different situations — the start was inside the collidee, or it simply met a
//          surface with no distance to travel first. `started_inside` is what separates
//          them; do not try to read that out of the time.
// `depth`  how far past the surface the contact sits, along `normal`. 0 means touching
//          rather than overlapping, which is what an ordinary crossing reports and what
//          a mover resting exactly on a surface reports at zero margin. Positive means
//          real penetration. If the query passed a `margin`, depth is measured against
//          the inflated surface instead, so the true signed gap is (margin - depth).
// `point`  where the contact is, in world space. For a crossing that is on the
//          collidee's surface; for an overlap at the start it is the query's own origin,
//          which is INSIDE the collidee — the surface is `point + normal * depth`.
// `impact` the feature of the MOVER that actually touches, for a swept solid — `point`
//          plus the mover's support along -normal, computed whether or not the mover is
//          turned. Segment queries have no Minkowski expansion, so there impact ==
//          point. (One exception lives outside this header: the GoldSrc BSP traceable's
//          own trace_solid keeps the traced centre for an UNORIENTED mover.)
// `normal` unit, pointing from the collidee back toward the collider — against the
//          direction of travel for a sweep, out of the collidee for an overlap.
// `velocity` the collidee's surface velocity at the contact, where it has one.
//
// `collider` / `collidee` are non-owning. The simulator owns its solids
// (via shared_ptr in simulator::solids_) and clears these pointers during
// remove_solid() so they never dangle past a tick. Callbacks may copy them
// freely; just don't cache one across a remove_solid() call.
template <typename T, typename Q> struct collision {
	using tr = scalar_traits<T>;

	T time = tr::one();
	T depth = T {};
	vec3<T> point;
	vec3<T> impact;
	vec3<T> normal;
	vec3<T> velocity;
	solid<T, Q> * collider = nullptr;
	solid<T, Q> * collidee = nullptr;
	// OR of every statically-overlapping (t == 0) collidee's trigger_scope.
	// Use to detect whether a trace ended up inside any tagged trigger volume.
	// Always 0 if no static overlap occurred.
	int trigger_scope = 0;
	// The segment began inside the collidee's blocking volume. Orthogonal to `time`: a
	// non-convex collidee can report a crossing further along AND have begun inside
	// something, and both facts are wanted — the ordinary case for a BSP, where one
	// solid holds a whole map.
	//
	// Segment path only. The solid path needs no equivalent because `depth` already
	// carries it there: at zero margin a swept trace reports depth 0 for resting on a
	// surface and positive only for real overlap, which is what the solver's
	// start-penetration branch keys on. A segment has no extent to measure a depth from.
	//
	// And `depth` cannot stand in for it here: it describes the reported CONTACT rather
	// than the origin (a crossing reports depth 0 however buried the start was), and
	// `test_inside` is non-strict, so a segment starting exactly ON a surface is inside
	// it with depth exactly 0 — the commonest pose there is.
	bool started_inside = false;
	// Which feature of a traceable collidee was hit (triangle, cell, brush, pointer),
	// as the traceable chose to name it. Only traceables set it; hop never reads it.
	uintptr_t user_id = 0;

	// User-provided on purpose, so the members above initialise field by field. Left an
	// aggregate, GCC on x86 clears the whole struct (88 bytes) with `rep stos`, whose
	// start-up cost outweighs the clear itself: ~15 ns on every collision built, which
	// made cheap pairs like box-vs-box ~25% slower.
	collision() {}

	// The report IS the start overlap, rather than something crossed later. Both halves are
	// needed and neither implies the other: a segment can begin inside a non-convex collidee
	// and still report a crossing further along (time > 0), and a contact at time 0 can be a
	// surface simply met with no distance to travel. Filter on this rather than spelling out
	// one half.
	bool is_start_overlap() const { return started_inside && time <= T {}; }

	collision & set(const collision & c) {
		time = c.time;
		depth = c.depth;
		point.set(c.point);
		impact.set(c.impact);
		normal.set(c.normal);
		velocity.set(c.velocity);
		collider = c.collider;
		collidee = c.collidee;
		trigger_scope = c.trigger_scope;
		started_inside = c.started_inside;
		user_id = c.user_id;
		return *this;
	}

	collision & reset() {
		time = tr::one();
		depth = T {};
		point.reset();
		impact.reset();
		normal.reset();
		velocity.reset();
		collider = nullptr;
		collidee = nullptr;
		trigger_scope = 0;
		started_inside = false;
		user_id = 0;
		return *this;
	}

	// started_inside is a property of the segment, not of the pair's ordering, so it
	// survives the swap unchanged.
	void invert() {
		std::swap(collider, collidee);
		neg(normal);
		neg(velocity);
	}
};

// The surfaces a traceable or manager reports beside its blocking hit, gathered for
// the simulator (see traceable.h). Fixed capacity, so discovery allocates nothing.
template <typename T, typename Q> struct contact_list {
	static constexpr int capacity = 8;
	collision<T, Q> items[capacity];
	int count = 0;
};

} // namespace hop
