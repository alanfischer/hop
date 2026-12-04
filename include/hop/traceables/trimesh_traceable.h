#pragma once

#include <hop/hop.h>
#include <algorithm>
#include <cstdint>
#include <numeric>
#include <vector>

#include <hop/traceables/triangle_collision.h>

// A traceable implementation for triangle meshes.  Stores triangles as
// vertices + index triplets and accelerates queries with a BVH over
// per-triangle AABBs.
//
// Each triangle may carry bits, tested against a trace's collide_with_bits; a hit
// reports the triangle's id as collision::user_id (its index unless set_triangle_ids
// says otherwise).

namespace hop {

template <typename T, typename Q = T>
class trimesh_traceable : public traceable<T, Q> {
	using tr = hop::scalar_traits<T>;

public:
	struct triangle {
		int i0, i1, i2;
	};

	void build(const hop::vec3<T> * verts, int vert_count,
	           const triangle * tris, int tri_count,
	           bool backface_collision = false) {
		backface_collision_ = backface_collision;
		verts_.assign(verts, verts + vert_count);
		tris_.assign(tris, tris + tri_count);

		// Precompute per-triangle normals
		normals_.resize(tri_count);
		for (int i = 0; i < tri_count; ++i) {
			auto & t = tris_[i];
			hop::vec3<T> e1, e2;
			hop::sub(e1, verts_[t.i1], verts_[t.i0]);
			hop::sub(e2, verts_[t.i2], verts_[t.i0]);
			hop::cross(normals_[i], e1, e2);
			hop::normalize_carefully(normals_[i], T {});
		}

		// Build BVH over triangle AABBs
		std::vector<std::pair<hop::aa_box<T>, int>> entries;
		entries.reserve(tri_count);
		for (int i = 0; i < tri_count; ++i) {
			hop::aa_box<T> box;
			tri_aabb(i, box);
			entries.push_back({ box, i });
		}
		bvh_.build(entries);
		bits_.clear();
		ids_.clear();
		find_active_edges();

		// Cache total bound
		if (!bvh_.empty()) {
			total_bound_ = bvh_.get_nodes()[0].box;
		}
	}

	// How far each triangle's BVH bound is grown, so a flat axis-aligned triangle is
	// still found by a query box that just grazes it. Call before build().
	void set_bound_padding(T padding) { bound_padding_ = padding; }

	// One entry per triangle, in build order; empty (the default) gives every triangle
	// all bits. Call after build().
	void set_triangle_bits(std::vector<int> bits) {
		bits_ = std::move(bits);
		if (!bits_.empty())
			bits_.resize(tris_.size(), -1);
	}

	// One id per triangle, in build order; empty (the default) uses the index. Call
	// after build().
	void set_triangle_ids(std::vector<uintptr_t> ids) {
		ids_ = std::move(ids);
		if (!ids_.empty())
			ids_.resize(tris_.size());
	}

	void get_bound(hop::aa_box<T> & result) override {
		result = total_bound_;
	}

	void trace_segment(hop::collision<T, Q> & result,
	                   const hop::vec3<T> & position,
	                   const hop::mat3<Q> & orientation,
	                   const hop::segment<T> & seg,
	                   const hop::trace_query & query) override {
		// Transform the ray into mesh-local space (mesh verts never move). For a
		// rotated mesh that's a rotate by Rᵀ about `position`, with the hit mapped
		// back by R; the common identity case is just the translate, with no matrix
		// math on the hot raycast path.
		static const hop::mat3<Q> identity;
		const bool rotated = (orientation != identity);
		hop::mat3<Q> Rt;
		hop::segment<T> local_seg;
		if (rotated) {
			hop::transpose(Rt, orientation);
			hop::vec3<T> rel;
			hop::sub(rel, seg.origin, position);
			hop::mul(local_seg.origin, Rt, rel);
			hop::mul(local_seg.direction, Rt, seg.direction);
		} else {
			hop::sub(local_seg.origin, seg.origin, position);
			local_seg.direction = seg.direction;
		}

		bvh_.query_ray(local_seg.origin, local_seg.direction, [&](int tri_idx, T & best_t) {
			if (!meets(query, tri_idx) || tri::culls_ray(query, normals_[tri_idx], local_seg.direction))
				return;
			const auto & t_ = tris_[tri_idx];
			hop::vec3<T> point, normal;
			T t = tri::ray_triangle(local_seg, verts_[t_.i0], verts_[t_.i1], verts_[t_.i2],
			                           normals_[tri_idx], point, normal);
			if (t < best_t && t < result.time && query.accepts(id_of(tri_idx))) {
				best_t = t;
				result.time = t;
				result.user_id = id_of(tri_idx);
				if (rotated) {
					hop::mul(result.point, orientation, point);
					hop::add(result.point, position);
					hop::mul(result.normal, orientation, normal);
				} else {
					hop::add(result.point, point, position);
					result.normal = normal;
				}
			}
		});
	}

	int trace_solid(hop::collision<T, Q> out[], int max_out,
	                hop::solid<T, Q> * s,
	                const hop::vec3<T> & position,
	                const hop::mat3<Q> & orientation,
	                const hop::segment<T> & seg, T margin, const hop::trace_query & query) override {
		return tri::trace_solid_triangles(out, max_out, s, position, orientation, seg, margin, query,
		    [&](const hop::aa_box<T> & q, auto && visit) {
			    bvh_.query_aabb(q, [&](int tri_idx) {
				    if (!meets(query, tri_idx))
					    return;
				    const auto & t = tris_[tri_idx];
				    visit(verts_[t.i0], verts_[t.i1], verts_[t.i2], normals_[tri_idx], id_of(tri_idx),
				          active_[tri_idx]);
			    });
		    });
	}

private:
	std::vector<hop::vec3<T>> verts_;
	std::vector<triangle> tris_;
	std::vector<hop::vec3<T>> normals_;
	std::vector<int> bits_;
	std::vector<uintptr_t> ids_;
	hop::bvh<T, int> bvh_;
	hop::aa_box<T> total_bound_;
	bool backface_collision_ = false;
	T bound_padding_ = tr::from_milli(1);
	std::vector<uint8_t> active_;  // per triangle: tri::edge_is_active for each edge

	uintptr_t id_of(int tri) const {
		return ids_.empty() ? static_cast<uintptr_t>(tri) : ids_[tri];
	}

	bool meets(const hop::trace_query & query, int tri) const {
		return query.meets(bits_.empty() ? -1 : bits_[tri]);
	}


	// Which edges are real features (see tri::edge_is_active). An edge with no
	// neighbour stays active, and so does one shared by more than one other surface. A
	// coincident twin (the same corners, either winding) is not a neighbour. Corners at
	// the same position are one corner here, whether or not the caller welded them.
	void find_active_edges() {
		const int n = (int)tris_.size();
		active_.assign(n, tri::all_edges);
		std::vector<int> canon(verts_.size());
		std::vector<int> order(verts_.size());
		std::iota(order.begin(), order.end(), 0);
		std::sort(order.begin(), order.end(), [&](int i, int j) {
			const auto & a = verts_[i];
			const auto & b = verts_[j];
			if (a.x != b.x) return a.x < b.x;
			if (a.y != b.y) return a.y < b.y;
			return a.z < b.z;
		});
		for (size_t k = 0; k < order.size(); ++k)
			canon[order[k]] = k > 0 && verts_[order[k]] == verts_[order[k - 1]] ? canon[order[k - 1]] : order[k];

		struct side {
			uint64_t key;
			int tri, k;
		};
		auto corners = [&](int t, int c[3]) {
			c[0] = canon[tris_[t].i0];
			c[1] = canon[tris_[t].i1];
			c[2] = canon[tris_[t].i2];
		};
		std::vector<side> sides;
		sides.reserve(n * 3);
		for (int t = 0; t < n; ++t) {
			int c[3];
			corners(t, c);
			for (int k = 0; k < 3; ++k) {
				uint64_t u = (uint32_t)c[k], v = (uint32_t)c[(k + 1) % 3];
				if (u > v)
					std::swap(u, v);
				sides.push_back({u << 32 | v, t, k});
			}
		}
		std::sort(sides.begin(), sides.end(), [](const side & a, const side & b) { return a.key < b.key; });
		for (size_t g = 0; g < sides.size();) {
			size_t end = g + 1;
			while (end < sides.size() && sides[end].key == sides[g].key)
				++end;
			for (size_t e = g; e < end; ++e) {
				int c[3];
				corners(sides[e].tri, c);
				const int k = sides[e].k;
				const int mine = c[(k + 2) % 3];
				int other = -1;
				bool many = false;
				for (size_t f = g; f < end; ++f) {
					if (f == e)
						continue;
					int d[3];
					corners(sides[f].tri, d);
					const int far = d[(sides[f].k + 2) % 3];
					if (far == mine)
						continue;  // a twin
					if (other < 0)
						other = far;
					else if (other != far)
						many = true;
				}
				if (other < 0 || many)
					continue;
				if (!tri::edge_is_active(normals_[sides[e].tri], verts_[c[k]], verts_[c[(k + 1) % 3]], verts_[other]))
					active_[sides[e].tri] &= ~(1u << k);
			}
			g = end;
		}
	}

	void tri_aabb(int idx, hop::aa_box<T> & box) const {
		auto & t = tris_[idx];
		box.mins = verts_[t.i0];
		box.maxs = verts_[t.i0];
		box.merge(verts_[t.i1]);
		box.merge(verts_[t.i2]);
		const T eps = bound_padding_;
		box.mins.x -= eps; box.mins.y -= eps; box.mins.z -= eps;
		box.maxs.x += eps; box.maxs.y += eps; box.maxs.z += eps;
	}

};

} // namespace hop
