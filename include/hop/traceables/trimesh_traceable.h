#pragma once

#include <hop/hop.h>
#include <type_traits>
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

template <typename T>
class trimesh_traceable : public traceable<T> {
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

	void trace_segment(hop::collision<T> & result,
	                   const hop::vec3<T> & position,
	                   const hop::mat3<T> & orientation,
	                   const hop::segment<T> & seg,
	                   const hop::trace_query & query) override {
		// Transform the ray into mesh-local space (mesh verts never move). For a
		// rotated mesh that's a rotate by Rᵀ about `position`, with the hit mapped
		// back by R; the common identity case is just the translate, with no matrix
		// math on the hot raycast path.
		static const hop::mat3<T> identity;
		const bool rotated = (orientation != identity);
		hop::mat3<T> Rt;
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

	void trace_solid(hop::collision<T> & result,
	                 hop::solid<T> * s,
	                 const hop::vec3<T> & position,
	                 const hop::mat3<T> & orientation,
	                 const hop::segment<T> & seg, T margin, const hop::trace_query & query) override {
		static const hop::mat3<T> identity;
		if (orientation != identity || tri::turned_mover(s)) {
			// Rotated mesh: the shared driver handles the frame transform + mover
			// spine reduction; we supply only the BVH broadphase over the local AABB.
			tri::trace_solid_rotated(result, s, position, orientation, seg, margin, seam_tol_, query,
			    [&](const hop::aa_box<T> & q, auto && visit) {
				    bvh_.query_aabb(q, [&](int tri_idx) {
					    if (!meets(query, tri_idx))
						    return;
					    const auto & tri = tris_[tri_idx];
					    visit(verts_[tri.i0], verts_[tri.i1], verts_[tri.i2], normals_[tri_idx], id_of(tri_idx));
				    });
			    });
			return;
		}
		// seg.origin = other solid's position, seg.direction = its movement
		// position = traceable's solid position
		//
		// The player is a CAPSULE; for capsule shapes we do real capsule-segment-
		// vs-triangle CLOSEST-POINT contact (Godot's approach), which fixes the two
		// bugs the old center+plane approximation couldn't:
		//   * Recovery pushes out along the triangle's FRONT face, by the true
		//     penetration, and never flips downward when the body sinks below a
		//     floor (the basement fall-through). One-sided front gating rejects the
		//     coincident back-wound twin on the BSP's mixed-winding ramps.
		//   * The swept cast is distance-based (two-sided by nature), so it stops
		//     the capsule at the surface from whichever side it approaches — no
		//     holes on the mixed-winding ramp — keeping penetration shallow so the
		//     recovery only ever sees the clean case.
		// Non-capsule shapes (boxes/spheres, e.g. area queries) keep the older
		// winding-agnostic support-plane approximation.

		// Bound of the other solid's shapes about its position, for the BVH query. Not a
		// merge of raw shape bounds: get_bound() is INTRINSIC (the shape's own frame), so
		// that silently drops every shape's local_position and local_rotation and the
		// solid's orientation with them, and an under-sized query box means missed
		// triangles.
		hop::aa_box<T> swept_box;
		s->get_bound_about_position(swept_box);

		// swept_box is in solid-local space; expand to cover the full sweep path
		// Work in mesh-local space (subtract traceable position)
		hop::vec3<T> local_origin;
		hop::sub(local_origin, seg.origin, position);

		hop::aa_box<T> query_box;
		query_box.mins.x = local_origin.x + swept_box.mins.x;
		query_box.mins.y = local_origin.y + swept_box.mins.y;
		query_box.mins.z = local_origin.z + swept_box.mins.z;
		query_box.maxs.x = local_origin.x + swept_box.maxs.x;
		query_box.maxs.y = local_origin.y + swept_box.maxs.y;
		query_box.maxs.z = local_origin.z + swept_box.maxs.z;

		// Zero-direction static-overlap (recovery) path. The swept cast's
		// "moving-into" guard skips everything when the direction is zero, so the
		// depenetration query is handled separately here.
		if (hop::dot(seg.direction, seg.direction) == T{}) {
			bool found = false;
			T best_depth = T{};
			bvh_.query_aabb(query_box, [&](int tri_idx) {
				if (!candidate(query, tri_idx, local_origin))
					return;
				const auto & tri = tris_[tri_idx];
				tri::query_triangle(query, id_of(tri_idx), result, found, best_depth, [&] {
					for (const auto & sh_ptr : s->get_shapes()) {
						tri::recover_shape_vs_triangle(sh_ptr.get(), local_origin, seg, margin, seam_tol_,
						    verts_[tri.i0], verts_[tri.i1], verts_[tri.i2], normals_[tri_idx],
						    result, found, best_depth);
					}
				});
			});
			return;
		}

		// Expand by endpoint
		hop::vec3<T> end;
		end.x = local_origin.x + seg.direction.x;
		end.y = local_origin.y + seg.direction.y;
		end.z = local_origin.z + seg.direction.z;
		hop::aa_box<T> end_box;
		end_box.mins.x = end.x + swept_box.mins.x;
		end_box.mins.y = end.y + swept_box.mins.y;
		end_box.mins.z = end.z + swept_box.mins.z;
		end_box.maxs.x = end.x + swept_box.maxs.x;
		end_box.maxs.y = end.y + swept_box.maxs.y;
		end_box.maxs.z = end.z + swept_box.maxs.z;
		query_box.merge(end_box);

		bool found = false;
		T best_depth = T {};
		bvh_.query_aabb(query_box, [&](int tri_idx) {
			if (!candidate(query, tri_idx, local_origin))
				return;
			const auto & tri = tris_[tri_idx];
			tri::query_triangle(query, id_of(tri_idx), result, found, best_depth, [&] {
				for (const auto & sh_ptr : s->get_shapes()) {
					tri::sweep_shape_vs_triangle(sh_ptr.get(), local_origin, seg, margin, seam_tol_,
					    verts_[tri.i0], verts_[tri.i1], verts_[tri.i2], normals_[tri_idx], result);
				}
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
	// World-space tolerance for accepting a contact just off a triangle, so
	// hairline seam / T-junction gaps can't tunnel a swept step. Used only by the
	// non-capsule (box/sphere) support-plane fallback; the capsule closest-point
	// path is distance-based and bridges seams up to the capsule radius for free.
	// ~1cm at the game's scale: bridges sub-cm mesh seams without papering over
	// real holes.
	T seam_tol_ = tr::from_int(1) / tr::from_int(100);

	uintptr_t id_of(int tri) const {
		return ids_.empty() ? static_cast<uintptr_t>(tri) : ids_[tri];
	}

	bool meets(const hop::trace_query & query, int tri) const {
		return query.meets(bits_.empty() ? -1 : bits_[tri]);
	}

	bool candidate(const hop::trace_query & query, int tri, const hop::vec3<T> & local_origin) const {
		return meets(query, tri) && !tri::culls_solid(query, normals_[tri], verts_[tris_[tri].i0], local_origin);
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
