#pragma once

#include <hop/math/mat3.h>
#include <hop/math/mixed.h>
#include <hop/math/support.h>

namespace hop {

// rotate_aabb's result for an identity R, without the matrix work: `box` rebuilt as
// center ± half-extent. That can differ from `box` itself by an ulp, so a caller that
// knows R is identity uses this to stay bit-identical to the rotated path.
template <typename T> inline void recenter_aabb(aa_box<T> & out, const aa_box<T> & box) {
	using tr = scalar_traits<T>;
	vec3<T> c, h;
	c.x = (box.mins.x + box.maxs.x) * tr::half();
	c.y = (box.mins.y + box.maxs.y) * tr::half();
	c.z = (box.mins.z + box.maxs.z) * tr::half();
	h.x = (box.maxs.x - box.mins.x) * tr::half();
	h.y = (box.maxs.y - box.mins.y) * tr::half();
	h.z = (box.maxs.z - box.mins.z) * tr::half();
	out.mins.x = c.x - h.x; out.maxs.x = c.x + h.x;
	out.mins.y = c.y - h.y; out.maxs.y = c.y + h.y;
	out.mins.z = c.z - h.z; out.maxs.z = c.z + h.z;
}

// AABB enclosing `box` after rotating it by `R` about the origin. Standard
// rotated-AABB: the rotated center R·c, expanded by |R|·half-extents. Identity
// R gives recenter_aabb(box). Safe to call with &out == &box.
template <typename T, typename Q> inline void rotate_aabb(aa_box<T> & out, const aa_box<T> & box, const mat3<Q> & R) {
	using qtr = scalar_traits<Q>;
	using tr = scalar_traits<T>;
	vec3<T> c, h;
	c.x = (box.mins.x + box.maxs.x) * tr::half();
	c.y = (box.mins.y + box.maxs.y) * tr::half();
	c.z = (box.mins.z + box.maxs.z) * tr::half();
	h.x = (box.maxs.x - box.mins.x) * tr::half();
	h.y = (box.maxs.y - box.mins.y) * tr::half();
	h.z = (box.maxs.z - box.mins.z) * tr::half();
	vec3<T> rc, rh;
	if constexpr (std::is_same_v<T, Q> && is_fixed_scalar_v<T>) {
		// Shortcuts for the usual body bound, the same bits as the full products: in a
		// fixed-point type each sum of products is exact before its one rounding. A
		// centred box's R·c is zero. A cube's (or sphere's) |R|·h is each row's sum
		// times h, as products of a common h sum to the product of the sum.
		const T zero {};
		if (c.x == zero && c.y == zero && c.z == zero)
			rc.reset();
		else
			mul(rc, R, c);
		if (h.x == h.y && h.y == h.z) {
			using F = detail::fused<T>;
			rh.x = F::round(F::mul(qtr::abs(R.at(0, 0)) + qtr::abs(R.at(0, 1)) + qtr::abs(R.at(0, 2)), h.x));
			rh.y = F::round(F::mul(qtr::abs(R.at(1, 0)) + qtr::abs(R.at(1, 1)) + qtr::abs(R.at(1, 2)), h.x));
			rh.z = F::round(F::mul(qtr::abs(R.at(2, 0)) + qtr::abs(R.at(2, 1)) + qtr::abs(R.at(2, 2)), h.x));
		} else {
			rh.x = dot3_as<T>(qtr::abs(R.at(0, 0)), h.x, qtr::abs(R.at(0, 1)), h.y, qtr::abs(R.at(0, 2)), h.z);
			rh.y = dot3_as<T>(qtr::abs(R.at(1, 0)), h.x, qtr::abs(R.at(1, 1)), h.y, qtr::abs(R.at(1, 2)), h.z);
			rh.z = dot3_as<T>(qtr::abs(R.at(2, 0)), h.x, qtr::abs(R.at(2, 1)), h.y, qtr::abs(R.at(2, 2)), h.z);
		}
	} else {
		mul(rc, R, c);
		rh.x = dot3_as<T>(qtr::abs(R.at(0, 0)), h.x, qtr::abs(R.at(0, 1)), h.y, qtr::abs(R.at(0, 2)), h.z);
		rh.y = dot3_as<T>(qtr::abs(R.at(1, 0)), h.x, qtr::abs(R.at(1, 1)), h.y, qtr::abs(R.at(1, 2)), h.z);
		rh.z = dot3_as<T>(qtr::abs(R.at(2, 0)), h.x, qtr::abs(R.at(2, 1)), h.y, qtr::abs(R.at(2, 2)), h.z);
	}
	out.mins.x = rc.x - rh.x; out.maxs.x = rc.x + rh.x;
	out.mins.y = rc.y - rh.y; out.maxs.y = rc.y + rh.y;
	out.mins.z = rc.z - rh.z; out.maxs.z = rc.z + rh.z;
}

template <typename T> inline void find_bounding_box(aa_box<T> & r, const sphere<T> & s) {
	T radius = s.radius;
	r.mins.set(-radius, -radius, -radius);
	r.maxs.set(radius, radius, radius);
	add(r, s.origin);
}

template <typename T> inline void find_bounding_box(aa_box<T> & r, const capsule<T> & c) {
	T radius = c.radius;
	const auto & d = c.direction;
	T zero_val {};

	if (d.x < zero_val) {
		r.mins.x = d.x - radius;
		r.maxs.x = radius;
	} else {
		r.mins.x = -radius;
		r.maxs.x = d.x + radius;
	}
	if (d.y < zero_val) {
		r.mins.y = d.y - radius;
		r.maxs.y = radius;
	} else {
		r.mins.y = -radius;
		r.maxs.y = d.y + radius;
	}
	if (d.z < zero_val) {
		r.mins.z = d.z - radius;
		r.maxs.z = radius;
	} else {
		r.mins.z = -radius;
		r.maxs.z = d.z + radius;
	}

	add(r, c.origin);
}

} // namespace hop
