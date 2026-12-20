#pragma once

#include <hop/math/aa_box.h>
#include <hop/math/capsule.h>
#include <hop/math/sphere.h>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>

namespace hop {

// A rounded axis-aligned box: the points within `radius` of the box with half extents
// `half`, centred on its owner's position. One shape for three: a sphere is half = 0, a
// box is radius = 0, a capsule along an axis is one nonzero half extent. Unturned, two of
// them sweep against each other as a point against a third (cores add, radii add).
template <typename T> struct rounded_box {
	vec3<T> half;
	T radius {};

	static rounded_box sphere(T r) { return { vec3<T>(), r }; }
	static rounded_box box(const vec3<T> & h) { return { h, T {} }; }
	// A capsule whose spine runs along `axis` (0 = x, 1 = y, 2 = z), `half_length`
	// either side of the centre.
	static rounded_box capsule(int axis, T half_length, T r) {
		vec3<T> h;
		(axis == 0 ? h.x : axis == 1 ? h.y : h.z) = half_length;
		return { h, r };
	}
};

// hop's own shapes as a rounded box, and where its centre sits (the shapes carry their
// offset, a rounded box doesn't). Exact: a sphere and a box always fit, a capsule when its
// spine runs along an axis; false for a slanted capsule, leaving out and centre alone.
template <typename T> bool to_rounded_box(rounded_box<T> & out, vec3<T> & centre, const sphere<T> & s) {
	out = rounded_box<T>::sphere(s.radius);
	centre = s.origin;
	return true;
}

template <typename T> bool to_rounded_box(rounded_box<T> & out, vec3<T> & centre, const aa_box<T> & b) {
	add(centre, b.mins, b.maxs);
	mul(centre, centre, scalar_traits<T>::half());
	sub(out.half, b.maxs, b.mins);
	mul(out.half, out.half, scalar_traits<T>::half());
	out.radius = T {};
	return true;
}

template <typename T> bool to_rounded_box(rounded_box<T> & out, vec3<T> & centre, const capsule<T> & c) {
	const T zero {};
	const int along = (c.direction.x != zero) + (c.direction.y != zero) + (c.direction.z != zero);
	if (along > 1)
		return false;
	using tr = scalar_traits<T>;
	mul(centre, c.direction, tr::half());
	add(centre, c.origin);
	out.half.set(tr::abs(c.direction.x) * tr::half(), tr::abs(c.direction.y) * tr::half(), tr::abs(c.direction.z) * tr::half());
	out.radius = c.radius;
	return true;
}

} // namespace hop
