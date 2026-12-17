#pragma once

#include <hop/lite.h>
#include <hop/traceable.h>
#include <hop/solid.h>

namespace hop {

// A hop::lite::traceable as a hop::traceable, so one piece of level geometry serves a
// hop::lite::world and a hop::simulator alike: write the traceable once, against lite's
// smaller interface, and give either world the same object.
//
//   my_level level;                                   // a hop::lite::traceable<T>
//   lite.set_traceable(&level);                       // a hop::lite::world
//   auto s = std::make_shared<hop::solid<T, Q>>();    // or a hop::simulator
//   s->add_shape(std::make_shared<hop::shape<T, Q>>(
//       std::make_unique<hop::lite_traceable<T, Q>>(&level)));
//   s->set_infinite_mass();
//   sim.add_solid(s);
//
// What the simulator gets is what the lite world would get:
//   - a mover is its bound, as a box: lite's colliders are boxes, spheres and capsules
//     that don't turn, and a level traceable sweeps a box (a hull) anyway. The box is the
//     mover's bound about its position, turned with it, so it fits a turned mover too.
//   - one surface per trace: the earliest hit, or the start overlap. Lite reports no
//     more, so a body in a corner holds one wall at a time (see SEVERAL SURFACES in
//     traceable.h); keep crowds on lite's own bodies, or on a traceable written for hop.
//   - margin grows the box by that much, as lite grows a collider by its radius, so a
//     speculative contact meets the inflated surface as the contract asks.
//   - an exact trace that starts touching and moves away from the surface, or along it,
//     is not blocked by it: lite's rule, and hop's.
//   - query: the lite traceable doesn't know of features, so the query reaches it as
//     collide_with_bits only (tested by the simulator). user_id comes through as given.
//   - the traceable sits where its solid is, unturned: lite has no orientation, so a
//     turned solid's orientation is ignored. Leave the level solid unturned.
template <typename T, typename Q = T> class lite_traceable : public traceable<T, Q> {
public:
	using tr = scalar_traits<T>;

	explicit lite_traceable(lite::traceable<T> * t) : traceable_(t) {}

	lite::traceable<T> * get_lite() const { return traceable_; }

	void get_bound(aa_box<T> & result) override { traceable_->get_bound(result); }

	void trace_segment(collision<T, Q> & result, const vec3<T> & position, const mat3<Q> &, const segment<T> & seg,
	                   const trace_query &) override {
		segment<T> local = seg;
		sub(local.origin, position);
		lite::trace_hit<T> hit;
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

	int trace_solid(collision<T, Q> out[], int max_out, solid<T, Q> * s, const vec3<T> & position, const mat3<Q> &,
	                const segment<T> & seg, T margin, const trace_query &) override {
		if (max_out < 1)
			return 0;
		// The mover's bound about its position: a box, and where its centre sits from the origin.
		aa_box<T> b;
		s->get_bound_about_position(b);
		vec3<T> centre, half;
		add(centre, b.mins, b.maxs);
		mul(centre, centre, tr::half());
		sub(half, b.maxs, b.mins);
		mul(half, half, tr::half());
		lite::collider<T> c = lite::collider<T>::box(half);
		c.radius = margin;

		segment<T> local = seg;
		add(local.origin, centre);
		sub(local.origin, position);
		lite::trace_hit<T> hit;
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
		// The witness on the surface: from the box's centre at impact, out along -normal by
		// the box's reach that way, then back out by however deep it sank.
		const T reach = tr::abs(hit.normal.x) * (half.x + margin) + tr::abs(hit.normal.y) * (half.y + margin) +
		                tr::abs(hit.normal.z) * (half.z + margin) - hit.depth;
		vec3<T> back;
		mul(back, hit.normal, -reach);
		add(col.impact, col.point, centre);
		add(col.impact, back);
		return 1;
	}

private:
	static void point_at(vec3<T> & p, const segment<T> & seg, T t) {
		mul(p, seg.direction, t);
		add(p, seg.origin);
	}

	lite::traceable<T> * traceable_;
};

} // namespace hop
