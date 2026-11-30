#pragma once

#include <cstdint>
#include <functional>

namespace hop {

// What one trace meets. The simulator tests collide_with_bits against whole solids
// (their collision_scope); a traceable applies all three to its own features —
// triangles, cells, brushes — so one mesh can answer different queries differently.
//
// The simulator's own sweeps pass the mover's collide_with_scope and nothing else.
struct trace_query {
	int collide_with_bits = -1;
	// Narrows only: a two-sided feature is met from the front alone. Never makes a
	// one-sided feature two-sided.
	bool cull_back_faces = false;
	// Optional veto per feature. user_id is what the traceable would report in
	// collision::user_id for that feature; hop never reads it.
	std::function<bool(uintptr_t user_id)> accept;

	bool meets(int feature_bits) const { return (feature_bits & collide_with_bits) != 0; }
	bool accepts(uintptr_t user_id) const { return !accept || accept(user_id); }
};

inline const trace_query default_trace_query {};

} // namespace hop
