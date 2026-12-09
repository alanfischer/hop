#pragma once

// Arithmetic across two scalar types: a simulator's position scalar T and its
// rotation scalar Q (see simulator<T, Q>).
//
// Positions need range and rotation needs fraction bits, so a scene can hold
// positions in one type (fixed8: ±128 m at 3.9 mm) and orientations and angular
// velocities in another (fixed16: 1.5e-5). The two meet wherever a rotation acts on a
// position, a spin crosses a lever arm, or an impulse changes a spin. The functions
// here are those meeting points:
//
//   scalar_cast<To>(v)        a value in another scalar type
//   mul_as<To>(a, b)          a·b, of any two scalar types, rounded once into To
//   div_as<To>(a, b)          a/b, likewise
//   dot2_as, dot3_as<To>      a0·b0 + a1·b1 (+ a2·b2), summed exactly and rounded once
//
// When every type involved is the same, each one is exactly the plain expression in
// that type (a * b, a / b, a0 * b0 + a1 * b1 + a2 * b2), so a simulator<T, T> computes
// what the rest of hop computes; in a fixed-point type that sum is fused (rounded once,
// hop/math/fused.h), as dot and cross are. Otherwise, between fixed-point types the work is
// done on the raw integers at full width and rounded to nearest (ties toward +∞)
// once at the end, so a mixed product is as good as the result type allows and the
// same on every platform. With a floating-point type in the mix it goes through
// double.
//
// The vec3/mat3/quat overloads at the bottom are the shapes the simulator needs: a
// rotation in Q acting on a vector in T, an inverse inertia in T turning an impulse
// into a spin change in Q, a spin in Q crossed with a lever arm in T.

#include <cstdint>
#include <hop/math/mat3.h>
#include <hop/math/quat.h>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>
#include <type_traits>

namespace hop {

namespace detail {

// A signed 128-bit integer for the full-width products of two fixed32 raws, kept
// portable (no __int128, through fixed32.h's smul128) so every compiler computes the
// same bits. Raws of 32 bits or fewer skip it: their products fit in int64.
struct wide {
	uint64_t hi = 0, lo = 0; // two's complement

	static constexpr wide from(int64_t v) { return { static_cast<uint64_t>(v < 0 ? -1 : 0), static_cast<uint64_t>(v) }; }

	static constexpr wide mul(int64_t a, int64_t b) {
		wide r;
		smul128(a, b, r.hi, r.lo);
		return r;
	}
	constexpr wide operator+(wide b) const {
		wide r;
		r.lo = lo + b.lo;
		r.hi = hi + b.hi + (r.lo < lo ? 1 : 0);
		return r;
	}
	// Arithmetic shift; s in [0, 127].
	constexpr wide shr(int s) const {
		if (s == 0)
			return *this;
		wide r;
		const uint64_t sign = (hi >> 63) ? ~uint64_t(0) : 0;
		if (s >= 64) {
			r.lo = s == 64 ? hi : static_cast<uint64_t>(static_cast<int64_t>(hi) >> (s - 64));
			r.hi = sign;
		} else {
			r.lo = (lo >> s) | (hi << (64 - s));
			r.hi = static_cast<uint64_t>(static_cast<int64_t>(hi) >> s);
		}
		return r;
	}
	// Shift left; s in [0, 63].
	constexpr wide shl(int s) const {
		if (s == 0)
			return *this;
		return { (hi << s) | (lo >> (64 - s)), lo << s };
	}
	constexpr int64_t low() const { return static_cast<int64_t>(lo); }
};

// v · 2^-s rounded to nearest, ties toward +∞ (s may be negative: a left shift).
constexpr wide round_shift(wide v, int s) {
	if (s <= 0)
		return v.shl(-s);
	return (v + wide::from(1).shl(s - 1)).shr(s);
}

// round_shift on int64, for products that fit: the same bits as the wide path. s may be
// negative (a left shift, done unsigned so it wraps rather than overflows).
constexpr int64_t round_shift64(int64_t v, int s) {
	if (s <= 0)
		return static_cast<int64_t>(static_cast<uint64_t>(v) << -s);
	return static_cast<int64_t>(static_cast<uint64_t>(v) + (uint64_t(1) << (s - 1))) >> s;
}

// Whether raws of these fixed types are at most 32 bits each (every hop fixed type but
// fixed32), so a product of two fits in int64; and whether three such products do,
// which needs one side at most 16 bits (fixed8).
template <typename A, typename B> constexpr bool narrow_product = sizeof(A::raw) <= 4 && sizeof(B::raw) <= 4;
template <typename A, typename B> constexpr bool narrow_dot = narrow_product<A, B> && (sizeof(A::raw) <= 2 || sizeof(B::raw) <= 2);
// Two such products fit unless both raws are full 32 bits (2·(2^31)² overflows).
template <typename A, typename B> constexpr bool narrow_dot2 = narrow_product<A, B> && (sizeof(A::raw) < 4 || sizeof(B::raw) < 4);

// A raw value of fixed type X from an int64: its low bits, as raw_to below.
template <typename X> constexpr X raw_to64(int64_t v) {
	if constexpr (sizeof(X::raw) > 4)
		return X::from_raw(v);
	else
		return X::from_raw(static_cast<int32_t>(static_cast<uint32_t>(v)));
}

// A raw value of fixed type X from a wide integer: its low bits, so it wraps as X's
// own arithmetic does.
template <typename X> constexpr X raw_to(wide v) {
	using raw_t = decltype(X::raw);
	if constexpr (sizeof(raw_t) > 4)
		return X::from_raw(v.low());
	else
		return X::from_raw(static_cast<int32_t>(static_cast<uint32_t>(v.lo)));
}

template <typename X> double to_double(X v) {
	if constexpr (std::is_floating_point_v<X>)
		return static_cast<double>(v);
	else
		return static_cast<double>(v.raw) / static_cast<double>(int64_t(1) << X::bits);
}

template <typename X> X from_double(double d) {
	if constexpr (std::is_floating_point_v<X>)
		return static_cast<X>(d);
	else {
		const double r = d * static_cast<double>(int64_t(1) << X::bits);
		const int64_t i = static_cast<int64_t>(r < 0 ? r - 0.5 : r + 0.5);
		return raw_to<X>(wide::from(i));
	}
}

} // namespace detail

// v in scalar type To. Between fixed types: exact when To has at least as many
// fraction bits, otherwise rounded to nearest (ties toward +∞); wraps as To does.
template <typename To, typename From> inline To scalar_cast(From v) {
	if constexpr (std::is_same_v<To, From>)
		return v;
	else if constexpr (is_fixed_scalar_v<To> && is_fixed_scalar_v<From>) {
		if constexpr (sizeof(From::raw) <= 4 && sizeof(To::raw) <= 4)
			return detail::raw_to64<To>(detail::round_shift64(v.raw, From::bits - To::bits));
		else
			return detail::raw_to<To>(detail::round_shift(detail::wide::from(v.raw), From::bits - To::bits));
	}
	else
		return detail::from_double<To>(detail::to_double(v));
}

// a·b rounded once into To.
template <typename To, typename A, typename B> inline To mul_as(A a, B b) {
	if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B>)
		return a * b;
	else if constexpr (is_fixed_scalar_v<To> && is_fixed_scalar_v<A> && is_fixed_scalar_v<B>) {
		constexpr int s = A::bits + B::bits - To::bits;
		if constexpr (detail::narrow_product<A, B>)
			return detail::raw_to64<To>(detail::round_shift64(int64_t(a.raw) * b.raw, s));
		else
			return detail::raw_to<To>(detail::round_shift(detail::wide::mul(a.raw, b.raw), s));
	}
	else
		return detail::from_double<To>(detail::to_double(a) * detail::to_double(b));
}

// a/b rounded toward zero into To; division by zero saturates in To.
template <typename To, typename A, typename B> inline To div_as(A a, B b) {
	if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B>)
		return a / b;
	else if constexpr (is_fixed_scalar_v<To> && is_fixed_scalar_v<A> && is_fixed_scalar_v<B>) {
		// (a / 2^Ab) / (b / 2^Bb) · 2^Tb = a · 2^(Tb + Bb − Ab) / b: a 64-bit quotient of the
		// shifted dividend, which only fixed32's raws can push past 64 bits.
		if (b.raw == 0)
			return scalar_cast<To>(a) / To {}; // To's own saturation
		constexpr int s = To::bits + B::bits - A::bits;
		int64_t n = static_cast<int64_t>(a.raw), d = static_cast<int64_t>(b.raw);
		if constexpr (s >= 0 && 8 * sizeof(A::raw) + s <= 63) {
			return detail::raw_to64<To>(static_cast<int64_t>(static_cast<uint64_t>(n) << s) / d);
		} else if constexpr (s >= 0) {
			const detail::wide w = detail::wide::from(n).shl(s);
			// A shifted dividend past 64 bits (a quotient far outside any hop range) goes through double.
			if (detail::wide::from(w.low()).hi != w.hi)
				return detail::from_double<To>(detail::to_double(a) / detail::to_double(b));
			return detail::raw_to<To>(detail::wide::from(w.low() / d));
		} else
			return detail::raw_to64<To>(n / static_cast<int64_t>(static_cast<uint64_t>(d) << -s));
	} else
		return detail::from_double<To>(detail::to_double(a) / detail::to_double(b));
}

// a0·b0 + a1·b1 + a2·b2, accumulated at full width and rounded once into To.
template <typename To, typename A, typename B> inline To dot3_as(A a0, B b0, A a1, B b1, A a2, B b2) {
	if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B> && is_fixed_scalar_v<To>) {
		using F = detail::fused<To>;
		return F::round(F::mul(a0, b0) + F::mul(a1, b1) + F::mul(a2, b2));
	} else if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B>)
		return a0 * b0 + a1 * b1 + a2 * b2;
	else if constexpr (is_fixed_scalar_v<To> && is_fixed_scalar_v<A> && is_fixed_scalar_v<B>) {
		constexpr int s = A::bits + B::bits - To::bits;
		if constexpr (detail::narrow_dot<A, B>) {
			const int64_t sum = int64_t(a0.raw) * b0.raw + int64_t(a1.raw) * b1.raw + int64_t(a2.raw) * b2.raw;
			return detail::raw_to64<To>(detail::round_shift64(sum, s));
		} else {
			const detail::wide sum = detail::wide::mul(a0.raw, b0.raw) + detail::wide::mul(a1.raw, b1.raw) + detail::wide::mul(a2.raw, b2.raw);
			return detail::raw_to<To>(detail::round_shift(sum, s));
		}
	} else
		return detail::from_double<To>(detail::to_double(a0) * detail::to_double(b0) + detail::to_double(a1) * detail::to_double(b1) +
		                               detail::to_double(a2) * detail::to_double(b2));
}

// a0·b0 + a1·b1, likewise.
template <typename To, typename A, typename B> inline To dot2_as(A a0, B b0, A a1, B b1) {
	if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B> && is_fixed_scalar_v<To>) {
		using F = detail::fused<To>;
		return F::round(F::mul(a0, b0) + F::mul(a1, b1));
	} else if constexpr (std::is_same_v<To, A> && std::is_same_v<To, B>)
		return a0 * b0 + a1 * b1;
	else if constexpr (is_fixed_scalar_v<To> && is_fixed_scalar_v<A> && is_fixed_scalar_v<B>) {
		constexpr int s = A::bits + B::bits - To::bits;
		if constexpr (detail::narrow_dot2<A, B>) {
			const int64_t sum = int64_t(a0.raw) * b0.raw + int64_t(a1.raw) * b1.raw;
			return detail::raw_to64<To>(detail::round_shift64(sum, s));
		} else {
			const detail::wide sum = detail::wide::mul(a0.raw, b0.raw) + detail::wide::mul(a1.raw, b1.raw);
			return detail::raw_to<To>(detail::round_shift(sum, s));
		}
	} else
		return detail::from_double<To>(detail::to_double(a0) * detail::to_double(b0) + detail::to_double(a1) * detail::to_double(b1));
}

// The epsilon for work done in the rotation scalar Q, given the simulator's epsilon in
// T: that epsilon itself when the two are one type, otherwise Q's own default (an
// epsilon sized for positions is far too coarse for a unit quaternion).
template <typename Q, typename T> inline Q rotation_epsilon(T epsilon) {
	if constexpr (std::is_same_v<Q, T>)
		return epsilon;
	else
		return scalar_traits<Q>::default_epsilon();
}

template <typename To, typename From> inline vec3<To> vec3_cast(const vec3<From> & v) {
	return { scalar_cast<To>(v.x), scalar_cast<To>(v.y), scalar_cast<To>(v.z) };
}

template <typename To, typename From> inline quat<To> quat_cast(const quat<From> & q) {
	return { scalar_cast<To>(q.x), scalar_cast<To>(q.y), scalar_cast<To>(q.z), scalar_cast<To>(q.w) };
}

// v/len in Q, len = |v| > 0: a direction worked out in T, kept at Q's precision.
// Same-type, it is v·(1/len), as the simulator has always computed it.
template <typename Q, typename T> inline vec3<Q> unit_as(const vec3<T> & v, T len) {
	if constexpr (std::is_same_v<Q, T>) {
		vec3<T> r;
		mul(r, v, scalar_traits<T>::one() / len);
		return r;
	} else
		return { div_as<Q>(v.x, len), div_as<Q>(v.y, len), div_as<Q>(v.z, len) };
}

// r = m·v with each row a dot3_as into r's type: a rotation in Q acting on a vector in
// T, or an inverse inertia in T turning an impulse in T into a spin change in Q. When
// all three types are one, the plain mul overload is the better match and is used.
template <typename To, typename A, typename B> inline void mul(vec3<To> & r, const mat3<A> & m, const vec3<B> & v) {
	const B vx = v.x, vy = v.y, vz = v.z; // r and v may alias
	r.x = dot3_as<To>(m.data[0], vx, m.data[3], vy, m.data[6], vz);
	r.y = dot3_as<To>(m.data[1], vx, m.data[4], vy, m.data[7], vz);
	r.z = dot3_as<To>(m.data[2], vx, m.data[5], vy, m.data[8], vz);
}

// r = v·s with each component rounded once into To. Same-type, it is mul(r, v, s).
template <typename To, typename A, typename B> inline void mul_as(vec3<To> & r, const vec3<A> & v, B s) {
	r.x = mul_as<To>(v.x, s);
	r.y = mul_as<To>(v.y, s);
	r.z = mul_as<To>(v.z, s);
}

// r = a·b component-wise (a diagonal inertia times a spin, say), each rounded once
// into To. Same-type, it is mul(r, a, b).
template <typename To, typename A, typename B> inline void mul_as(vec3<To> & r, const vec3<A> & a, const vec3<B> & b) {
	r.x = mul_as<To>(a.x, b.x);
	r.y = mul_as<To>(a.y, b.y);
	r.z = mul_as<To>(a.z, b.z);
}

// a·b of vectors in two scalar types, summed exactly and rounded once into To.
// Same-type, it is dot(a, b).
template <typename To, typename A, typename B> inline To dot_as(const vec3<A> & a, const vec3<B> & b) {
	return dot3_as<To>(a.x, b.x, a.y, b.y, a.z, b.z);
}

// r = a × b with a in Q and b in T, into T: a spin crossed with a lever arm is the
// velocity of the point at its end. Each component's two products are summed exactly
// and rounded once. Same-type, the plain cross overload is the better match.
template <typename T, typename Q> inline void cross(vec3<T> & r, const vec3<Q> & a, const vec3<T> & b) {
	const vec3<T> bb(b); // r and b may alias (a, in another type, cannot)
	r.x = dot2_as<T>(a.y, bb.z, -a.z, bb.y);
	r.y = dot2_as<T>(a.z, bb.x, -a.x, bb.z);
	r.z = dot2_as<T>(a.x, bb.y, -a.y, bb.x);
}

// r = mᵀ·v, without building the transpose.
template <typename T, typename Q> inline void mul_transposed(vec3<T> & r, const mat3<Q> & m, const vec3<T> & v) {
	const T vx = v.x, vy = v.y, vz = v.z;
	r.x = dot3_as<T>(m.data[0], vx, m.data[1], vy, m.data[2], vz);
	r.y = dot3_as<T>(m.data[3], vx, m.data[4], vy, m.data[5], vz);
	r.z = dot3_as<T>(m.data[6], vx, m.data[7], vy, m.data[8], vz);
}

// r = a·b with a in Q and b in T (r in T): R·M. And r = a·b with a in T, b in Q: M·Rᵀ.
template <typename T, typename Q> inline void mul(mat3<T> & r, const mat3<Q> & a, const mat3<T> & b) {
	for (int row = 0; row < 3; ++row)
		for (int col = 0; col < 3; ++col)
			r.data[row + col * 3] = dot3_as<T>(a.data[row], b.data[col * 3], a.data[row + 3], b.data[1 + col * 3], a.data[row + 6], b.data[2 + col * 3]);
}
template <typename T, typename Q> inline void mul(mat3<T> & r, const mat3<T> & a, const mat3<Q> & b) {
	for (int row = 0; row < 3; ++row)
		for (int col = 0; col < 3; ++col)
			r.data[row + col * 3] = dot3_as<T>(b.data[col * 3], a.data[row], b.data[1 + col * 3], a.data[row + 3], b.data[2 + col * 3], a.data[row + 6]);
}

// r = q rotating v, a unit quat in Q acting on a vector in T: through q's matrix,
// so the vector is rounded once per component.
template <typename T, typename Q> inline void mul(vec3<T> & r, const quat<Q> & q, const vec3<T> & v) {
	mat3<Q> m;
	set_mat3_from_quat(m, q);
	mul(r, m, v);
}

} // namespace hop
