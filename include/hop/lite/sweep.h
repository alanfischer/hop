#pragma once

// hop::lite's one pair test: sweep a point against a rounded box. Part of hop/lite.h.

#include <cstdint>
#include <type_traits>
#include <hop/math/vec3.h>
#include <hop/lite/platform.h>
#include <hop/lite/config.h>

namespace hop {
namespace lite {

namespace detail {

// The three parts of sweep_point_rounded_box (below), each its own step.

// Is P inside the rounded box? If so, fill `out` with the way out and how deep it is.
template <typename T> HOP_LITE_STEP bool rb_inside(sweep_hit<T> & out, const T * P, const T * H, T r) {
	using tr = scalar_traits<T>;
	const T zero {};
	// Where does p start? The excess over the core along each axis tells us.
	T ex[3];
	T ex2 = zero;
	for (int i = 0; i < 3; ++i) {
		const T a = tr::abs(P[i]);
		ex[i] = a > H[i] ? a - H[i] : zero;
		// Past the rounding on one axis is outside, whatever the others: the usual
		// case, decided without squaring anything. (Exact: squaring is monotonic, so
		// ex² would be at least r² and fail the test below anyway.)
		if (ex[i] > r)
			return false;
	}
	for (int i = 0; i < 3; ++i)
		if (ex[i] != zero) // usually zero: skip the multiply
			ex2 += ex[i] * ex[i];
	// Inside: within the rounding, or (with no rounding) strictly within the core.
	bool inside = ex2 < r * r;
	if (r == zero && ex2 == zero) {
		inside = true;
		for (int i = 0; i < 3; ++i)
			if (tr::abs(P[i]) >= H[i])
				inside = false;
	}
	if (!inside)
		return false;
	{
		// Out through the nearest face, or away from the core if p is in a rounded
		// edge or corner zone.
		out.hit = true;
		out.time = zero;
		if (ex2 == zero) {
			int best = 0;
			T best_gap = H[0] - tr::abs(P[0]);
			for (int i = 1; i < 3; ++i) {
				const T gap = H[i] - tr::abs(P[i]);
				if (gap < best_gap) {
					best_gap = gap;
					best = i;
				}
			}
			T n[3] = { zero, zero, zero };
			n[best] = P[best] < zero ? -tr::one() : tr::one();
			out.normal = vec3<T>(n[0], n[1], n[2]);
			out.depth = best_gap + r;
		} else {
			const T len = tr::sqrt(ex2);
			const T inv_len = tr::one() / len; // one divide, then multiplies
			T n[3];
			for (int i = 0; i < 3; ++i)
				n[i] = P[i] < zero ? -(ex[i] * inv_len) : ex[i] * inv_len;
			out.normal = vec3<T>(n[0], n[1], n[2]);
			out.depth = r - len;
		}
		return true;
	}

}

// The faces: a slab test against the box grown by r. 0: no hit; 1: a face hit, in
// `out`; 2: the move reaches the grown box in an edge or corner zone, at Q.
template <typename T> HOP_LITE_STEP int rb_faces(sweep_hit<T> & out, T * Q, const T * P, const T * D, const T * H, T r) {
	using tr = scalar_traits<T>;
	const T zero {};
	// Outside. Faces first: the slab test against the box grown by r. A point exactly
	// on a face counts as outside it, so a resting body that presses in is caught.
	T t_enter = zero;
	int enter_axis = -1;
	for (int i = 0; i < 3; ++i) {
		const T lim = H[i] + r;
		if (P[i] >= lim) {
			if (D[i] >= zero)
				return 0; // outside this slab and not closing
			const T t = (P[i] - lim) / -D[i];
			if (t > t_enter || enter_axis < 0) {
				t_enter = t;
				enter_axis = i;
			}
		} else if (P[i] <= -lim) {
			if (D[i] <= zero)
				return 0;
			const T t = (-lim - P[i]) / D[i];
			if (t > t_enter || enter_axis < 0) {
				t_enter = t;
				enter_axis = i;
			}
		}
	}
	if (t_enter > tr::one())
		return 0;
	// The point where the move meets the grown box (p itself if it is already inside
	// that box but outside the rounding).
	bool in_core_shadow = true; // within the core on every axis but the entry one
	for (int i = 0; i < 3; ++i) {
		// On the entry axis only Q's sign is used below, and it is P's.
		Q[i] = enter_axis < 0 || i == enter_axis ? P[i] : P[i] + D[i] * t_enter;
		if (i != enter_axis && tr::abs(Q[i]) > H[i])
			in_core_shadow = false;
		if (i != enter_axis && tr::abs(Q[i]) > H[i] + r)
			return 0; // misses the grown box altogether
	}
	if (enter_axis >= 0 && in_core_shadow) {
		T n[3] = { zero, zero, zero };
		n[enter_axis] = P[enter_axis] < zero ? -tr::one() : tr::one();
		out.hit = true;
		out.time = t_enter;
		out.normal = vec3<T>(n[0], n[1], n[2]);
		return 1;
	}
	return 2;

}

// How far rb_edges may scale a short move up, as 2^shift: 2^10, or less for a
// fixed-point T whose range (max_raw) won't hold 2^(shift+1), as fixed8's ±128 won't.
template <typename T, typename = void> struct rescale_limit {
	static constexpr int shift = 10;
};
template <typename T> struct rescale_limit<T, std::void_t<decltype(T::max_raw)>> {
	static constexpr int shift = [] {
		int s = 10;
		while ((int64_t(T::one_raw) << (s + 1)) > int64_t(T::max_raw) + 1)
			--s;
		return s;
	}();
};

// The edges and corners reachable from Q: cylinder and sphere solves.
template <typename T> HOP_LITE_STEP void rb_edges(sweep_hit<T> & out, const T * Q, const T * P, const T * D, const T * H, T r) {
	using tr = scalar_traits<T>;
	const T zero {};
	// Edges and corners. With no rounding there are none: a box meets a box face first.
	if (r == zero)
		return;
	// Until the move crosses the whole core on some axis, every rounded feature it can
	// reach belongs to one corner: on each axis, the side p is already past, or else the
	// side it is heading for. Try that corner's sphere and its three edges' cylinders.
	// (A move that does cross, as through a thin core's shadow, tries the next corner: below.)
	T C[3];
	for (int i = 0; i < 3; ++i) {
		const bool neg = tr::abs(Q[i]) > H[i] ? Q[i] < zero : D[i] < zero;
		C[i] = neg ? -H[i] : H[i];
	}
	// A short move loses its precision when squared in fixed point, so solve with the
	// move scaled up by 2^shift (exact). Along the scaled move the same points come
	// 2^shift times sooner: the whole move ends at t' = 1/2^shift, and t = t'·2^shift.
	T s[3] = { D[0], D[1], D[2] };
	int shift = 0;
	constexpr int max_shift = rescale_limit<T>::shift;
	{
		T m = tr::max_val(tr::abs(s[0]), tr::max_val(tr::abs(s[1]), tr::abs(s[2])));
		while (m < tr::half() && shift < max_shift && m > zero) {
			for (int i = 0; i < 3; ++i)
				s[i] = s[i] + s[i];
			m = m + m;
			++shift;
		}
	}
	T scale = tr::one(), end = tr::one(); // 2^shift and 2^-shift, both exact
	for (int i = 0; i < shift; ++i) {
		scale = scale + scale;
		end = end * tr::half();
	}

	T best_t;         // in scaled time; anything past `end` is a miss
	int best_feature; // -1: corner sphere, 0..2: edge along that axis
	const T rr = r * r;
	for (;;) {
		best_t = end + end;
		best_feature = -2;
		// Each feature's quadratic sums the same per-axis products, less its own axis.
		T ss[3], rs[3], rel2[3];
		for (int i = 0; i < 3; ++i) {
			const T rel = P[i] - C[i];
			ss[i] = s[i] * s[i];
			rs[i] = rel * s[i];
			rel2[i] = rel * rel;
		}
		// Sphere at the corner, then cylinders along each axis (skipping the axis' own
		// coordinate), each as a quadratic a·t² + 2b·t + c = 0 for its earliest root.
		for (int f = -1; f < 3; ++f) {
			if (f >= 0 && H[f] == zero)
				continue; // a zero-length edge is just the corner
			T a = zero, b = zero, c = -rr;
			for (int i = 0; i < 3; ++i) {
				if (i == f)
					continue;
				a += ss[i];
				b += rs[i];
				c += rel2[i];
			}
			if (b >= zero || a == zero)
				continue; // not closing on this feature
			const T disc = b * b - a * c;
			if (disc < zero)
				continue;
			T t = (-b - tr::sqrt(disc)) / a;
			if (t < zero)
				t = zero;
			if (t >= best_t)
				continue;
			if (f >= 0) {
				// The cylinder is only the edge between the corner and its neighbour.
				const T along = P[f] + s[f] * t;
				if (tr::abs(along) > H[f])
					continue;
			}
			best_t = t;
			best_feature = f;
		}
		// Did the move cross the core on some axis first, from C's side out past the
		// other? From there on the features are the other side's, so a contact found
		// later than that isn't the first one. Take the earliest crossing and try again.
		// Each axis crosses at most once.
		T cross_t = best_feature == -2 || best_t > end ? end : best_t;
		int cross = -1;
		for (int i = 0; i < 3; ++i) {
			if (H[i] == zero || (C[i] < zero) == (D[i] < zero) || D[i] == zero)
				continue; // no other side, or already heading for C's
			const T to = P[i] + D[i];
			if (C[i] < zero ? to <= H[i] : to >= -H[i])
				continue; // the whole move stops short of the other side
			const T t = (-C[i] - P[i]) / s[i];
			if (t < cross_t) {
				cross_t = t;
				cross = i;
			}
		}
		if (cross < 0)
			break;
		C[cross] = -C[cross];
	}
	if (best_feature == -2 || best_t > end)
		return;
	out.hit = true;
	out.time = best_t * scale;
	// The normal is (point − nearest feature point) / r: no sqrt needed.
	const T inv_r = tr::one() / r;
	T n[3];
	for (int i = 0; i < 3; ++i)
		n[i] = i == best_feature ? zero : (P[i] + s[i] * best_t - C[i]) * inv_r;
	out.normal = vec3<T>(n[0], n[1], n[2]);
}

} // namespace detail

// Sweep the point p along d (the whole move is t ∈ [0, 1]) against the rounded box of
// half extents h and radius r centered at the origin. Exact: the box faces are a slab
// test against the box grown by r; edges and corners are cylinder and sphere solves.
// A point already inside reports time 0, the way out (normal) and how deep it is.
namespace detail {
// sweep_point_rounded_box on arrays, into `out` (which must start as a miss): what
// the simulator calls, without copying vectors or a returned hit (copies are dear on an
// 8-bit CPU).
template <typename T> void sweep_rb(sweep_hit<T> & out, const T * P, const T * D, const T * H, T r) {
	if (rb_inside(out, P, H, r))
		return;
	T Q[3];
	if (rb_faces(out, Q, P, D, H, r) == 2)
		rb_edges(out, Q, P, D, H, r);
}
} // namespace detail

template <typename T> sweep_hit<T> sweep_point_rounded_box(const vec3<T> & p, const vec3<T> & d, const vec3<T> & h, T r) {
	sweep_hit<T> out;
	const T P[3] = { p.x, p.y, p.z };
	const T D[3] = { d.x, d.y, d.z };
	const T H[3] = { h.x, h.y, h.z };
	detail::sweep_rb(out, P, D, H, r);
	return out;
}

} // namespace lite
} // namespace hop
