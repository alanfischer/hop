#pragma once

#include <cassert>
#include <memory>
#include <type_traits>

#include <hop/shape.h>
#include <hop/solid.h>
#include <hop/traceable.h>
#include <hop/traceables/simple_traceable.h>

// Optional, not in hop.h.

namespace hop {

// make_traceable: a simple_traceable (simple_traceable.h) as a full traceable, for a
// hop::shape. It doesn't own the simple traceable, which must outlive the shape:
//
//   my_level level;                                   // a hop::simple_traceable<T>
//   auto s = std::make_shared<hop::solid<T, Q>>();
//   s->add_shape(std::make_shared<hop::shape<T, Q>>(hop::make_traceable<Q>(&level)));
//   s->set_infinite_mass();
//   sim.add_solid(s);
//
// (make_traceable(&level) when Q is T.)
//
// What the simple traceable gives up against a full one:
//   - a mover is its shape as a rounded box: exact for an unturned solid of one sphere,
//     box or axis-aligned capsule (to_rounded_box, hop/math/rounded_box.h). Anything
//     else, turned or of several shapes, is swept as its bound about its position.
//   - one surface per trace: the earliest hit, or the start overlap. A body in a corner
//     holds one wall at a time (see SEVERAL SURFACES in traceable.h); keep crowds on a
//     full traceable.
//   - margin grows the box's radius by that much, so a speculative contact meets the
//     inflated surface as the contract asks.
//   - query: it doesn't know of features, so the query reaches it as collide_with_bits
//     only (tested by the simulator). user_id comes through as given.
//   - it sits where its solid is, unturned. A turned solid or shape asserts: leave the
//     geometry unturned.
namespace detail {

template <typename T, typename Q = T> class simple_traceable_adapter : public traceable<T, Q> {
public:
	using tr = scalar_traits<T>;

	explicit simple_traceable_adapter(simple_traceable<T> * t) : traceable_(t) {}

	simple_traceable<T> * get_simple() const { return traceable_; }

	void get_bound(aa_box<T> & result) override { traceable_->get_bound(result); }

	void trace_segment(collision<T, Q> & result, const vec3<T> & position, const mat3<Q> & orientation,
	                   const segment<T> & seg, const trace_query &) override {
		assert(orientation == mat3<Q>() && "a simple_traceable can't be turned");
		(void)orientation;
		segment<T> local = seg;
		sub(local.origin, position);
		simple_trace_hit<T> hit;
		traceable_->trace_segment(hit, local);
		if (!hit.hit || hit.time >= result.time)
			return;
		result.time = hit.time;
		result.depth = hit.depth;
		result.normal = hit.normal;
		result.started_inside = hit.time == T {} && hit.depth > T {};
		result.user_id = hit.user_id;
		point_at(result.point, seg, hit.time);
		result.impact.set(result.point);
	}

	int trace_solid(collision<T, Q> out[], int max_out, solid<T, Q> * s, const vec3<T> & position,
	                const mat3<Q> & orientation, const segment<T> & seg, T margin, const trace_query &) override {
		assert(orientation == mat3<Q>() && "a simple_traceable can't be turned");
		(void)orientation;
		if (max_out < 1)
			return 0;
		// The mover as a rounded box, and where its centre sits from its position.
		rounded_box<T> c;
		vec3<T> centre;
		mover_shape(c, centre, s);
		c.radius += margin;

		segment<T> local = seg;
		add(local.origin, centre);
		sub(local.origin, position);
		simple_trace_hit<T> hit;
		traceable_->trace_solid(hit, c, local);
		if (!hit.hit)
			return 0;
		const bool moving = dot(seg.direction, seg.direction) != T {};
		if (margin == T {} && moving && hit.time == T {} && dot(seg.direction, hit.normal) >= T {})
			return 0; // leaving, or sliding along: not blocked

		collision<T, Q> & col = out[0];
		col.reset();
		col.time = hit.time;
		col.depth = hit.depth;
		col.normal = hit.normal;
		col.user_id = hit.user_id;
		point_at(col.point, seg, hit.time);
		// The witness on the surface: from the mover's centre at impact, out along -normal by
		// its reach that way (its core's, then its radius), then back by however deep it sank.
		const T reach = tr::abs(hit.normal.x) * c.half.x + tr::abs(hit.normal.y) * c.half.y +
		                tr::abs(hit.normal.z) * c.half.z + c.radius - hit.depth;
		vec3<T> back;
		mul(back, hit.normal, -reach);
		add(col.impact, col.point, centre);
		add(col.impact, back);
		return 1;
	}

private:
	// One unturned sphere, box or axis-aligned capsule exactly; otherwise the bound.
	static void mover_shape(rounded_box<T> & c, vec3<T> & centre, solid<T, Q> * s) {
		const auto & shapes = s->get_shapes();
		if (shapes.size() == 1 && !s->is_oriented() && !shapes[0]->is_rotated()) {
			const auto & sh = *shapes[0];
			switch (sh.get_type()) {
			case shape_type::sphere:
				if (to_rounded_box(c, centre, sh.get_sphere()))
					return;
				break;
			case shape_type::box:
				if (to_rounded_box(c, centre, sh.get_box()))
					return;
				break;
			case shape_type::capsule:
				if (to_rounded_box(c, centre, sh.get_capsule()))
					return;
				break;
			default:
				break;
			}
		}
		aa_box<T> b;
		s->get_bound_about_position(b);
		to_rounded_box(c, centre, b);
	}

	static void point_at(vec3<T> & p, const segment<T> & seg, T t) {
		mul(p, seg.direction, t);
		add(p, seg.origin);
	}

	simple_traceable<T> * traceable_;
};

} // namespace detail

// A simple traceable as a full one, for shape(std::unique_ptr<traceable<T, Q>>). Q, the
// simulator's rotation scalar, defaults to T.
template <typename Q = void, typename T>
std::unique_ptr<traceable<T, std::conditional_t<std::is_void<Q>::value, T, Q>>> make_traceable(simple_traceable<T> * t) {
	return std::make_unique<detail::simple_traceable_adapter<T, std::conditional_t<std::is_void<Q>::value, T, Q>>>(t);
}

} // namespace hop
