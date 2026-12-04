#pragma once

#include <hop/fwd.h>

#include <hop/bvh.h>
#include <hop/manager.h>
#include <hop/math/intersect.h>
#include <hop/solid.h>

#include <algorithm>
#include <iterator>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hop {

// A concrete hop::manager implementation that uses BVHs for spatial
// acceleration. Static solids live in one BVH; dynamic solids live in a
// second BVH that is refit each tick from the solids' current world bounds
// (topology fixed; rebuilt only when solids are added/removed). Below
// linear_scan_threshold solids in either category, queries fall back to
// a linear scan — for small N, the tree traversal loses to a tight loop.
//
// Usage:
//   bvh_manager<float> mgr;
//   simulator.set_manager(&mgr);
//   simulator.add_solid(wall);    // registered here too, as static (infinite mass)
//   simulator.add_solid(player);  // ...and as dynamic
//
// The simulator registers every solid it holds (manager::solid_added) and drops
// the ones it removes, so nothing is added twice. A solid with infinite mass at the
// time it is added goes in the static tree, anything else in the dynamic one;
// add_solid(s, is_static) moves a solid to the other tree, for an infinite-mass
// body the game moves every tick (a lift, a door) or a finite-mass one that never
// moves.
//
// Static BVH: rebuilt lazily on the next query after a static add/remove. A static
// solid whose world_bound changes is noticed at the start of the next tick and the
// tree rebuilt then; call mark_dirty() to have a query between ticks see it.
//
// Dynamic BVH: refit happens automatically in pre_update(dt), so as
// long as the simulator drives the tick the dynamic tree is always fresh
// at the start of a tick. After many ticks the topology drifts (objects
// leave their initial clusters), inflating internal-node AABBs and
// degrading query precision; rebuild_dynamic() is exposed for callers
// who want to recover quality periodically.

template <typename T, typename Q = T> class bvh_manager : public manager<T, Q> {
public:
	// Register `s` in the static or the dynamic tree. The simulator does this itself
	// for every solid it holds (see solid_added), classifying by mass; call it to put a
	// solid in the other tree. Registering a solid already in the asked-for tree does
	// nothing, and one in the other tree moves.
	void add_solid(solid<T, Q> * s, bool is_static) {
		auto [found, inserted] = tree_of_.try_emplace(s, is_static);
		if (!inserted) {
			if (found->second == is_static)
				return;
			remove_from_tree(s, found->second);
			found->second = is_static;
		}
		if (is_static) {
			static_solids_.push_back(s);
			dirty_ = true;
		} else {
			dynamic_solids_.push_back(s);
			dynamic_dirty_ = true;
		}
		// iteration_order_ contains both buckets, so any add invalidates it —
		// including static adds, which leave dynamic_dirty_ untouched.
		order_dirty_ = true;
	}

	// Called by the simulator; calling it again for a solid already gone is harmless.
	void remove_solid(solid<T, Q> * s) {
		auto found = tree_of_.find(s);
		if (found == tree_of_.end())
			return;
		remove_from_tree(s, found->second);
		tree_of_.erase(found);
	}

	// Mark the static BVH stale, for a query before the next tick to see a static
	// solid that moved or changed shape (pre_update notices it otherwise).
	void mark_dirty() { dirty_ = true; }

	// Mark the dynamic BVH's leaf bounds stale without invalidating topology.
	// For callers that move dynamic solids outside the simulator tick (an engine
	// integration moving trigger volumes, say) and still need the next query to
	// see current bounds. Unlike mark_dirty() this costs an O(n) refit rather
	// than a sort-and-rebuild. Topology is refreshed by pre_update(), so a caller
	// that never steps a simulator over this manager calls that once a tick.
	void mark_dynamic_moved() { dynamic_moved_ = true; }

	void rebuild() {
		entries_.clear();
		static_bounds_.resize(static_solids_.size());
		for (size_t i = 0; i < static_solids_.size(); ++i) {
			auto * s = static_solids_[i];
			const aa_box<T> & bound = s->get_world_bound();
			static_bounds_[i] = bound;
			if (s->get_shapes().empty())
				continue;
			entries_.push_back({ bound, s });
		}

		bvh_.build(entries_);
		dirty_ = false;
	}

	// Refit the dynamic BVH in place from current world bounds, keeping topology.
	// Never a rebuild: a caller that moves solids between queries refits once per
	// query, many times a tick, and drift is a matter of ticks, not queries.
	void refit_dynamic() {
		dynamic_bvh_.refit([](solid<T, Q> * s) { return s->get_world_bound(); });
		dynamic_moved_ = false;
	}

	// Rebuild dynamic BVH topology from current world bounds. Cheap refits
	// suffice between rebuilds, but call this if dynamics have drifted far
	// from their initial spatial clustering and queries are returning too
	// many false positives.
	void rebuild_dynamic() {
		entries_.clear();
		for (auto * s : dynamic_solids_) {
			if (s->get_shapes().empty())
				continue;
			entries_.push_back({ s->get_world_bound(), s });
		}

		dynamic_bvh_.build(entries_);
		dynamic_dirty_ = false;
		dynamic_moved_ = false;
		ticks_since_dynamic_rebuild_ = 0;

		// The order is not taken from this tree (see rebuild_iteration_order), but an
		// add or a remove is what usually brings us here, so keep it in step.
		if (order_dirty_)
			rebuild_iteration_order();
	}

	// Rebuild the simulator's update order: dynamics in insertion order, statics
	// after them. Invariant the simulator relies on: the order must contain
	// *every* solid this manager owns exactly once, so its size equals
	// dynamic_solids_.size() + static_solids_.size().
	//
	// CANONICAL, and that is the whole point. Both vectors are insertion-ordered
	// (remove_solid erases, which preserves the relative order of the rest), so
	// this order is the solids' solve_id_ order — a pure function of WHICH
	// solids exist, never of when this manager last touched its trees.
	//
	// Not the dynamic BVH's DFS leaf order, tempting as that is for cache
	// locality: it is a function of the tree's TOPOLOGY, which is rebuilt on an
	// add/remove or every dynamic_rebuild_period ticks and only refit in
	// between, so the same solids in the same places would iterate in a
	// different order depending on when they were added relative to the last
	// rebuild. A Gauss-Seidel solve is order-dependent, so that is a different
	// simulation: two peers running one jointed ragdoll from byte-identical
	// inputs come out 0.3m apart in a single tick when one builds its bones
	// inside a physics tick (rebuild, then throw) and the other between two
	// (throw, then rebuild). Order is the one thing a solver must not take from
	// history. The BVH accelerates every broad-phase query; it does not decide
	// who is solved first.
	void rebuild_iteration_order() {
		iteration_order_.clear();
		iteration_order_.reserve(dynamic_solids_.size() + static_solids_.size());
		for (auto * s : dynamic_solids_)
			iteration_order_.push_back(s);
		for (auto * s : static_solids_)
			iteration_order_.push_back(s);
		order_dirty_ = false;
	}

	int get_static_count() const { return static_cast<int>(static_solids_.size()); }
	int get_dynamic_count() const { return static_cast<int>(dynamic_solids_.size()); }

	// ---- manager<T, Q> interface ----

	// Below this static-count, skip the BVH and scan inline — a tree traversal
	// of 10-15 nodes loses to iterating ~20 AABBs in a flat array (virtual
	// dispatch + pointer chasing costs more than the saved comparisons).
	// Measured break-even is around 10-15 statics; 20 leaves headroom.
	static constexpr int linear_scan_threshold = 20;

	// Force a full rebuild of the dynamic BVH every N ticks even when no
	// solids have been added or removed. Refit-only preserves topology, so
	// after objects rearrange the internal-node AABBs grow loose and queries
	// return more false positives. Rebuilding restores tight clustering.
	// 16 ticks was the sweet spot in the bounce_stress 10000-sphere scene
	// (sweep over 16/32/64/128/256 showed flatter curve past 16; rebuild
	// cost is ~1 ms/build at N=10000, well below the savings).
	static constexpr int dynamic_rebuild_period = 16;

	int find_solids_in_aa_box(const aa_box<T> & box, solid<T, Q> * solids[], int max_solids,
	                          int collide_with_bits = -1) override {
		// -1 means "no filter", not "all bits": it must keep reporting scope-0 solids,
		// which a bitwise test against -1 would drop.
		const bool filter = collide_with_bits != -1;
		int count = 0;
		auto accepts = [&](solid<T, Q> * s) {
			return !filter || (collide_with_bits & s->get_collision_scope()) != 0;
		};

		if (static_cast<int>(static_solids_.size()) >= linear_scan_threshold) {
			if (dirty_)
				rebuild();
			bvh_.query_aabb(box, [&](solid<T, Q> * s) {
				if (count < max_solids && accepts(s)) {
					solids[count] = s;
					count++;
				}
			});
		} else {
			for (auto * s : static_solids_) {
				if (count >= max_solids)
					break;
				if (s->get_shapes().empty())
					continue;
				if (!accepts(s))
					continue;
				if (test_intersection(box, s->get_world_bound())) {
					solids[count] = s;
					count++;
				}
			}
		}

		// Dynamics: BVH above threshold, linear scan below. Refit normally
		// happens in pre_update; rebuild lazily here only if we're stale and
		// no tick has yet driven the refit (e.g., direct caller queries).
		if (static_cast<int>(dynamic_solids_.size()) >= linear_scan_threshold) {
			if (dynamic_dirty_) {
				rebuild_dynamic();
			} else if (dynamic_moved_) {
				refit_dynamic();
			}
			dynamic_bvh_.query_aabb(box, [&](solid<T, Q> * s) {
				if (count < max_solids && accepts(s)) {
					solids[count] = s;
					count++;
				}
			});
		} else {
			for (auto * s : dynamic_solids_) {
				if (count >= max_solids)
					break;
				if (!accepts(s))
					continue;
				if (test_intersection(box, s->get_world_bound())) {
					solids[count] = s;
					count++;
				}
			}
		}

		return count;
	}

	// bvh_manager is broad-phase only — find_solids_in_aa_box accelerates the
	// simulator's scan, but this manager contributes no geometry of its own.
	// trace_segment / trace_solid stay no-ops; engine integrations that want
	// to merge in external geometry (level BSP, heightfield, static trimesh)
	// should subclass manager<T, Q> directly and override these. See manager.h.
	void trace_segment(collision<T, Q> &, const segment<T> &, const trace_query &) override {}
	int trace_solid(collision<T, Q>[], int, solid<T, Q> *, const segment<T> &, const trace_query &, T) override { return 0; }

	// Refresh the dynamic BVH at the start of every tick. Rebuild when
	// topology is stale (adds/removes since last rebuild) or every
	// dynamic_rebuild_period ticks to recover from drift; otherwise refit.
	// Below threshold the linear scan is faster, so we skip the BVH work.
	void pre_update(T dt) override {
		// A static solid that moved since the static tree was built (a body the game
		// moves while it has infinite mass) would be missed where it now is.
		if (!dirty_ && static_cast<int>(static_solids_.size()) >= linear_scan_threshold) {
			for (size_t i = 0; i < static_solids_.size(); ++i) {
				if (static_solids_[i]->get_world_bound() != static_bounds_[i]) {
					dirty_ = true;
					break;
				}
			}
		}
		if (static_cast<int>(dynamic_solids_.size()) < linear_scan_threshold)
			return;
		// The order follows adds and removes and nothing else, so it is
		// refreshed on its own dirty flag rather than off the back of a rebuild
		// (see rebuild_iteration_order).
		if (order_dirty_)
			rebuild_iteration_order();
		if (dynamic_dirty_ || ++ticks_since_dynamic_rebuild_ >= dynamic_rebuild_period) {
			rebuild_dynamic();
			ticks_since_dynamic_rebuild_ = 0;
		} else {
			dynamic_bvh_.refit([](solid<T, Q> * s) { return s->get_world_bound(); });
			dynamic_moved_ = false;
		}
	}
	void post_update(T dt) override {}
	void pre_update(solid<T, Q> * s, T dt) override {}
	void intra_update(solid<T, Q> * s, T dt) override {}
	bool collision_response(solid<T, Q> * s, vec3<T> & position, vec3<T> & remainder, collision<T, Q> & col) override {
		return false;
	}
	void post_update(solid<T, Q> * s, T dt) override {}

	// The simulator's membership notifications (manager.h): register by mass, unless
	// the caller already chose a tree for this solid.
	void solid_added(solid<T, Q> * s) override {
		if (tree_of_.count(s) == 0)
			add_solid(s, s->has_infinite_mass());
	}
	void solid_removed(solid<T, Q> * s) override { remove_solid(s); }

	// Spatial-locality iteration order. Returned when the dynamic BVH is in
	// active use — below that threshold the linear-scan fallback wouldn't
	// have a meaningful order to suggest.
	const std::vector<solid<T, Q> *> * get_iteration_order() const override {
		if (static_cast<int>(dynamic_solids_.size()) < linear_scan_threshold)
			return nullptr;
		return &iteration_order_;
	}

private:
	// Take `s` out of the tree's list (not tree_of_). Lists hold solids oldest first;
	// searching from the back makes simulator::set_manager's newest-first detach O(1)
	// per solid instead of O(n).
	void remove_from_tree(solid<T, Q> * s, bool is_static) {
		auto & list = is_static ? static_solids_ : dynamic_solids_;
		auto it = std::find(list.rbegin(), list.rend(), s);
		if (it == list.rend())
			return;
		list.erase(std::next(it).base());
		(is_static ? dirty_ : dynamic_dirty_) = true;
		// Drop the now-dangling pointer from the cached order immediately; it may be
		// read again before the next rebuild.
		order_dirty_ = true;
	}

	std::vector<solid<T, Q> *> static_solids_;
	std::vector<solid<T, Q> *> dynamic_solids_;
	std::vector<solid<T, Q> *> iteration_order_;
	std::vector<std::pair<aa_box<T>, solid<T, Q> *>> entries_; // rebuild scratch
	std::unordered_map<solid<T, Q> *, bool> tree_of_;  // every registered solid -> is it in the static tree
	std::vector<aa_box<T>> static_bounds_;  // static_solids_' world bounds when the static tree was built
	bvh<T, solid<T, Q> *> bvh_;
	bvh<T, solid<T, Q> *> dynamic_bvh_;
	bool dirty_ = false;
	bool dynamic_dirty_ = false;
	bool order_dirty_ = false;
	int ticks_since_dynamic_rebuild_ = 0;
	bool dynamic_moved_ = false;
};

} // namespace hop
