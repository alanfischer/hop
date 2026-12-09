#pragma once

#include <hop/math/plane.h>
#include <hop/math/vec3.h>
#include <vector>

namespace hop {

// Convex polyhedron defined by its bounding half-spaces. `planes` is the
// authoritative representation. `vertices` is a cache populated lazily by
// ensure_vertices() (called from support() and bounding-box queries).
//
// `edges` is a second lazy cache, of its edge directions (ensure_edges(), for the
// oriented polytope sweep).
//
// If you mutate `planes` directly after the caches have been populated, clear
// `vertices` and `edges` (or call rebuild_vertices()) — they are not auto-invalidated.
template <typename T> struct convex_solid {
	std::vector<plane<T>> planes;
	mutable std::vector<vec3<T>> vertices;
	mutable std::vector<vec3<T>> edges;

	convex_solid() = default;

	convex_solid & set(const convex_solid & cs) {
		planes = cs.planes;
		vertices = cs.vertices;
		edges = cs.edges;
		return *this;
	}
};

} // namespace hop
