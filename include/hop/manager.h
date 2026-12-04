#pragma once

#include <hop/fwd.h>

#include <hop/collision.h>
#include <hop/math/segment.h>
#include <hop/trace_query.h>

#include <vector>

namespace hop {


// Pluggable spatial / engine-integration interface. A manager hooks into the
// simulator at three independent axes — implementations are free to use any
// subset and leave the rest as no-ops:
//
//   1. Broad-phase acceleration. Override find_solids_in_aa_box to replace
//      the simulator's linear scan with a BVH, octree, BSP, etc. Return -1
//      to fall through to the default scan. See bvh_manager.
//
//   2. External / custom geometry. Override trace_segment and trace_solid
//      to merge in collisions against geometry that is NOT in the simulator's
//      solid list — e.g. a host engine's level BSP, a heightfield, or a
//      static trimesh registered outside hop. The simulator calls these
//      after its own per-solid loop. trace_solid reports every surface the
//      body touches, with the same contract as a traceable's (traceable.h), and
//      each becomes a contact of its own. Managers that only accelerate
//      broad-phase (like bvh_manager) leave them as no-ops. `query` is the
//      trace's, with the same contract as a traceable's.
//
//      trace_solid takes a `margin` (0 = exact). Under the speculative-contacts
//      pipeline the simulator passes speculative_margin during discovery so near-resting
//      contacts against external geometry are found the same way primitive pairs
//      are; report result.depth against the inflated surface (the caller recovers
//      the true gap as margin - depth). The sweep_slide path and the public
//      trace_solid query pass margin 0. A hit with no owning solid
//      (result.collider == nullptr) is treated as a contact against an immovable
//      world anchor.
//
//   3. Lifecycle / response hooks. The pre/post/intra_update and
//      collision_response methods let a host engine observe or override
//      per-tick and per-solid behavior (e.g. routing collision response
//      through an engine's character controller).
//
//   4. Membership. solid_added / solid_removed tell the manager which solids the
//      simulator holds: simulator::add_solid and remove_solid call them, and
//      set_manager replays every solid already added. A broad-phase manager
//      registers bodies from these, so a caller adds each solid once, to the
//      simulator. Optional; the defaults ignore them.
template <typename T, typename Q> class manager {
public:
	virtual ~manager() = default;

	// collide_with_bits filters the result to solids whose collision_scope shares a bit
	// with it, the same test trace_segment applies; -1 (the default) reports every
	// overlap, scope-0 solids included. Pass a mask whenever the caller would filter by
	// one anyway: rejecting solids inside the traversal keeps them from consuming slots
	// in the caller's fixed-capacity result buffer, where — since the static bucket is
	// drained first — they can crowd out the moving bodies the caller actually wanted.
	virtual int find_solids_in_aa_box(const aa_box<T> & box, solid<T, Q> * solids[], int max_solids,
	                                  int collide_with_bits = -1) = 0;
	virtual void trace_segment(collision<T, Q> & result, const segment<T> & seg, const trace_query & query) = 0;
	// Fills out[0..count) and returns count, at most max_out, with the traceable
	// contract for several surfaces (traceable.h).
	virtual int trace_solid(collision<T, Q> out[], int max_out, solid<T, Q> * s, const segment<T> & seg,
	                        const trace_query & query, T margin) = 0;
	virtual void pre_update(T dt) = 0;
	virtual void post_update(T dt) = 0;
	virtual void pre_update(solid<T, Q> * s, T dt) = 0;
	virtual void intra_update(solid<T, Q> * s, T dt) = 0;
	virtual bool collision_response(solid<T, Q> * s, vec3<T> & position, vec3<T> & remainder, collision<T, Q> & col) = 0;
	virtual void post_update(solid<T, Q> * s, T dt) = 0;

	// See (4) above. Called after the simulator has taken the solid on, and before it
	// lets go of it.
	virtual void solid_added(solid<T, Q> *) {}
	virtual void solid_removed(solid<T, Q> *) {}

	// Optional: a per-tick iteration order for the simulator's update loop.
	// Returning non-null commits to including every solid the simulator should
	// update — solids in the simulator but absent from this list will be
	// skipped. Pointers must stay valid until the next manager mutation
	// (add/remove/rebuild). Default null = simulator uses its own solids_ order.
	virtual const std::vector<solid<T, Q> *> * get_iteration_order() const { return nullptr; }
};

} // namespace hop
