#pragma once

#include <hop/math/segment.h>
#include <hop/math/support.h>
#include <hop/scalar_traits.h>

#include <cstdint>
#include <type_traits>

namespace hop {

// test_inside
template <typename T> inline bool test_inside(const plane<T> & p, const vec3<T> & point) {
	return dot(point, p.normal) <= p.distance;
}

template <typename T> inline bool test_inside(const sphere<T> & s, const vec3<T> & point) {
	return length_squared(point, s.origin) <= scalar_traits<T>::square(s.radius);
}

template <typename T> inline bool test_inside(const aa_box<T> & box, const vec3<T> & point) {
	return point.x >= box.mins.x && point.y >= box.mins.y && point.z >= box.mins.z && point.x <= box.maxs.x &&
	       point.y <= box.maxs.y && point.z <= box.maxs.z;
}

// test_intersection
template <typename T> inline bool test_intersection(const aa_box<T> & a, const aa_box<T> & b) {
	return !(a.mins.x > b.maxs.x || a.mins.y > b.maxs.y || a.mins.z > b.maxs.z || b.mins.x > a.maxs.x ||
	         b.mins.y > a.maxs.y || b.mins.z > a.maxs.z);
}

// find_intersection: segment vs plane
template <typename T>
inline T find_intersection(const segment<T> & seg, const plane<T> & p, vec3<T> & point, vec3<T> & normal) {
	using tr = scalar_traits<T>;
	T d = dot(p.normal, seg.direction);
	T zero_val {};
	if (d != zero_val) {
		T t = (p.distance - dot(p.normal, seg.origin)) / d;
		mul(point, seg.direction, t);
		add(point, seg.origin);
		normal = p.normal;
		if (t < zero_val || t > tr::one())
			return tr::one();
		return t;
	}
	return tr::one();
}

namespace detail {
// b² − a·c for |p + t·v|² = r², where a = |v|², b = p·v, c = |p|² − r². Floating point
// only. Past 64 radii the two products cancel (a sphere 30000 away loses a radius of 1
// entirely, and long rays overflow b²), so measure the miss distance at the closest
// approach instead: b² − a·c = a·(r² − |p − (b/a)·v|²). Nearer starts lose at most
// ~12 bits and keep the cheaper form.
// Out of line, or the compiler if-converts it and every near call pays its divide.
template <typename T> HOP_COLD T far_sphere_discriminant(const vec3<T> & p, const vec3<T> & v, T a, T b, T r) {
	vec3<T> f;
	mul(f, v, b / a);
	sub(f, p, f);
	return a * (r * r - length_squared(f));
}

template <typename T> inline T sphere_discriminant(const vec3<T> & p, const vec3<T> & v, T a, T b, T r, T c) {
	if (c < r * r * T(4096))
		return b * b - a * c;
	return far_sphere_discriminant(p, v, a, b, r);
}

// fixed16 only. The sphere quadratic squares the motion: a body moving 1 cm a tick has
// a = |v|² ≈ 6 raw units and b² ≈ 2, so the discriminant rounds away and a slow body
// sweeps straight into its neighbour (every sphere in a resting pile, each tick). Its
// times are invariant under a uniform scale, so lift p, v and r by a power of two
// first: a shift on the raw bits, the same idea as project()'s segment-pair rescale.
// Only ever up, and capped so |p|², b² and a·c stay under 2^14: one shift is chosen
// from the components' top bits, so it adds no compares per axis.
inline void fixed16_sphere_rescale(vec3<fixed16> & p, vec3<fixed16> & v, fixed16 & r) {
	auto mag = fixed16_mag;
	auto topbit = fixed16_topbit;
	const uint32_t mv = mag(v.x.raw) | mag(v.y.raw) | mag(v.z.raw);
	if (mv == 0)
		return;
	// log2 of the largest component, give or take one: of p (and r), and of v.
	const int dp = topbit(mag(p.x.raw) | mag(p.y.raw) | mag(p.z.raw) | mag(r.raw)) - fixed16::bits;
	const int dv = topbit(mv) - fixed16::bits;
	// After a shift s, |p| < √3·2^(dp+1+s) and |v| < √3·2^(dv+1+s). So |p|² < 2^14 needs
	// s <= 5 - dp, and b², a·c < |p|²|v|² < 2^14 need 4s <= 6 - 2dp - 2dv (rounded down).
	int shift = 5 - dp;
	const int pair = 6 - 2 * dp - 2 * dv;
	const int pair_shift = pair >= 0 ? pair / 4 : -((-pair + 3) / 4);
	if (pair_shift < shift)
		shift = pair_shift;
	if (shift <= 0)
		return;
	auto up = [shift](fixed16 & f) { // shift as unsigned: `<<` on a negative is UB
		f.raw = static_cast<int32_t>(static_cast<uint32_t>(f.raw) << shift);
	};
	up(p.x); up(p.y); up(p.z);
	up(v.x); up(v.y); up(v.z);
	up(r);
}
} // namespace detail

// find_intersection: segment vs sphere
template <typename T>
inline T find_intersection(const segment<T> & seg, const sphere<T> & sph, vec3<T> & point, vec3<T> & normal) {
	using tr = scalar_traits<T>;
	T zero_val {};
	const auto & so = seg.origin;
	const auto & sd = seg.direction;
	const auto & sp = sph.origin;

	vec3<T> diff;
	sub(diff, so, sp);
	vec3<T> v(sd);
	T r = sph.radius;
	if constexpr (std::is_same_v<T, fixed16>)
		detail::fixed16_sphere_rescale(diff, v, r);
	T a = length_squared(v);
	if (a <= zero_val)
		return tr::one();

	T b = dot(diff, v);
	T c = length_squared(diff) - tr::square(r);
	T time1 = tr::one();

	T discr;
	if constexpr (is_fixed_scalar_v<T>)
		discr = b * b - a * c;
	else
		discr = detail::sphere_discriminant(diff, sd, a, b, sph.radius, c);
	if (discr < zero_val) {
		return tr::one();
	} else if (discr > zero_val) {
		T root = tr::sqrt(discr);
		if constexpr (is_fixed_scalar<T>::value) {
			// The roots as (−b ∓ root)/a lose the near one to cancellation when root ≈ |b|,
			// a segment starting just off the surface: fixed16's sqrt is good to ~2e-4,
			// enough to turn a body leaving a neighbour into a hit at t≈0 and one closing
			// on it into a miss. So take q = −b − sign(b)·root, which adds like signs, and
			// the near root as c/q (the roots' product is c/a).
			// Every divide below runs only with a quotient in [0, 1]: a near-zero-length
			// segment makes 1/a overflow, which fixed32's divide faults on with MSVC
			// (_div128) and truncates on GCC.
			if (b < zero_val) { // closing on the centre: q = root − b > 0
				const T q = root - b;
				if (c >= zero_val) { // starts outside: enters at c/q
					if (c > q)
						return tr::one();
					time1 = c / q;
				} else { // starts inside: leaves at q/a
					if (q > a)
						return tr::one();
					time1 = q / a;
				}
			} else { // leaving it: both roots are <= 0 unless the segment starts inside
				if (c > zero_val)
					return tr::one();
				const T q = b + root; // −q, > 0
				if (-c > q)
					return tr::one(); // starts inside and is still inside at the end
				time1 = (-c) / q;    // the exit
			}
			mul(point, sd, time1);
			add(point, so);
		} else {
			T inv_a = tr::one() / a;
			time1 = ((-b) - root) * inv_a;
			T time2 = ((-b) + root) * inv_a;

			if (time1 > tr::one() || time2 < zero_val) {
				return tr::one();
			} else if (time1 >= zero_val) {
				mul(point, sd, time1);
				add(point, so);
			} else {
				// Segment starts inside sphere — use exit point
				time1 = time2;
				mul(point, sd, time1);
				add(point, so);
			}
		}
	} else {
		if constexpr (is_fixed_scalar<T>::value) {
			if (-b < zero_val || -b > a) // outside [0, 1]; dividing could overflow
				return tr::one();
		}
		time1 = (-b) / a;
		if (zero_val <= time1 && time1 <= tr::one()) {
			mul(point, sd, time1);
			add(point, so);
		} else {
			return tr::one();
		}
	}

	if (time1 != tr::one()) {
		sub(normal, point, sp);
		normalize_carefully(normal, zero_val);
	}
	return time1;
}

// find_intersection: segment vs aa_box
template <typename T>
inline T find_intersection(const segment<T> & seg, const aa_box<T> & box, vec3<T> & point, vec3<T> & normal) {
	using tr = scalar_traits<T>;
	const auto & so = seg.origin;
	const auto & sd = seg.direction;
	const auto & bmn = box.mins;
	const auto & bmx = box.maxs;
	T zero_val {};
	T neg_one = -tr::one();

	bool inside = true;
	char qx, qy, qz;
	int which_plane;
	T max_tx {}, max_ty {}, max_tz {};
	T cand_x {}, cand_y {}, cand_z {};
	T cnorm_x = neg_one, cnorm_y = neg_one, cnorm_z = neg_one;
	T time = tr::one();

	// X
	if (so.x <= bmn.x) {
		qx = 0;
		cand_x = bmn.x;
		inside = false;
	} else if (so.x >= bmx.x) {
		qx = 1;
		cand_x = bmx.x;
		cnorm_x = tr::one();
		inside = false;
	} else {
		qx = 2;
	}
	// Y
	if (so.y <= bmn.y) {
		qy = 0;
		cand_y = bmn.y;
		inside = false;
	} else if (so.y >= bmx.y) {
		qy = 1;
		cand_y = bmx.y;
		cnorm_y = tr::one();
		inside = false;
	} else {
		qy = 2;
	}
	// Z
	if (so.z <= bmn.z) {
		qz = 0;
		cand_z = bmn.z;
		inside = false;
	} else if (so.z >= bmx.z) {
		qz = 1;
		cand_z = bmx.z;
		cnorm_z = tr::one();
		inside = false;
	} else {
		qz = 2;
	}

	if (inside)
		return zero_val;

	if (qx != 2 && sd.x != zero_val)
		max_tx = (cand_x - so.x) / sd.x;
	else
		max_tx = neg_one;
	if (qy != 2 && sd.y != zero_val)
		max_ty = (cand_y - so.y) / sd.y;
	else
		max_ty = neg_one;
	if (qz != 2 && sd.z != zero_val)
		max_tz = (cand_z - so.z) / sd.z;
	else
		max_tz = neg_one;

	if (max_tx > max_ty && max_tx > max_tz) {
		which_plane = 0;
		time = max_tx;
		normal.set(cnorm_x, zero_val, zero_val);
	} else if (max_ty > max_tz) {
		which_plane = 1;
		time = max_ty;
		normal.set(zero_val, cnorm_y, zero_val);
	} else {
		which_plane = 2;
		time = max_tz;
		normal.set(zero_val, zero_val, cnorm_z);
	}

	if (time < zero_val || time > tr::one())
		return tr::one();

	if (which_plane != 0) {
		point.x = so.x + time * sd.x;
		if (point.x < bmn.x || point.x > bmx.x)
			return tr::one();
	} else {
		point.x = cand_x;
	}
	if (which_plane != 1) {
		point.y = so.y + time * sd.y;
		if (point.y < bmn.y || point.y > bmx.y)
			return tr::one();
	} else {
		point.y = cand_y;
	}
	if (which_plane != 2) {
		point.z = so.z + time * sd.z;
		if (point.z < bmn.z || point.z > bmx.z)
			return tr::one();
	} else {
		point.z = cand_z;
	}

	return time;
}

} // namespace hop
