#pragma once

#include <hop/math/fused.h>
#include <hop/scalar_traits.h>

#include <cstdint>
#include <type_traits>

namespace hop {

template <typename T> struct vec3 {
	T x {}, y {}, z {};

	constexpr vec3() = default;
	constexpr vec3(T x_, T y_, T z_) : x(x_), y(y_), z(z_) {}

	vec3 & set(const vec3 & v) {
		x = v.x;
		y = v.y;
		z = v.z;
		return *this;
	}
	vec3 & set(T x_, T y_, T z_) {
		x = x_;
		y = y_;
		z = z_;
		return *this;
	}
	vec3 & reset() {
		x = T {};
		y = T {};
		z = T {};
		return *this;
	}

	T * data() { return &x; }
	const T * data() const { return &x; }

	bool operator==(const vec3 & v) const { return x == v.x && y == v.y && z == v.z; }
	bool operator!=(const vec3 & v) const { return !(*this == v); }

	vec3 operator+(const vec3 & v) const { return { x + v.x, y + v.y, z + v.z }; }
	vec3 operator-(const vec3 & v) const { return { x - v.x, y - v.y, z - v.z }; }
	vec3 operator*(T f) const { return { x * f, y * f, z * f }; }
	vec3 operator*(const vec3 & v) const { return { x * v.x, y * v.y, z * v.z }; }
	vec3 operator-() const { return { -x, -y, -z }; }

	void operator+=(const vec3 & v) {
		x += v.x;
		y += v.y;
		z += v.z;
	}
	void operator-=(const vec3 & v) {
		x -= v.x;
		y -= v.y;
		z -= v.z;
	}
	void operator*=(T f) {
		x *= f;
		y *= f;
		z *= f;
	}

	T & operator[](int i) { return *((&x) + i); }
	T operator[](int i) const { return *((&x) + i); }
};

template <typename T> vec3<T> operator*(T f, const vec3<T> & v) { return { v.x * f, v.y * f, v.z * f }; }

// Constants
template <typename T> struct constants {
	static vec3<T> zero_vec3() { return {}; }
	static vec3<T> one_vec3() {
		using tr = scalar_traits<T>;
		return { tr::one(), tr::one(), tr::one() };
	}
	static vec3<T> x_unit_vec3() {
		using tr = scalar_traits<T>;
		return { tr::one(), T {}, T {} };
	}
	static vec3<T> neg_x_unit_vec3() {
		using tr = scalar_traits<T>;
		return { -tr::one(), T {}, T {} };
	}
	static vec3<T> y_unit_vec3() {
		using tr = scalar_traits<T>;
		return { T {}, tr::one(), T {} };
	}
	static vec3<T> neg_y_unit_vec3() {
		using tr = scalar_traits<T>;
		return { T {}, -tr::one(), T {} };
	}
	static vec3<T> z_unit_vec3() {
		using tr = scalar_traits<T>;
		return { T {}, T {}, tr::one() };
	}
	static vec3<T> neg_z_unit_vec3() {
		using tr = scalar_traits<T>;
		return { T {}, T {}, -tr::one() };
	}
};

// Free functions
template <typename T> inline void neg(vec3<T> & r, const vec3<T> & v) {
	r.x = -v.x;
	r.y = -v.y;
	r.z = -v.z;
}

template <typename T> inline void neg(vec3<T> & v) {
	v.x = -v.x;
	v.y = -v.y;
	v.z = -v.z;
}

template <typename T> inline void add(vec3<T> & r, const vec3<T> & a, const vec3<T> & b) {
	r.x = a.x + b.x;
	r.y = a.y + b.y;
	r.z = a.z + b.z;
}

template <typename T> inline void add(vec3<T> & r, const vec3<T> & v) {
	r.x += v.x;
	r.y += v.y;
	r.z += v.z;
}

template <typename T> inline void sub(vec3<T> & r, const vec3<T> & a, const vec3<T> & b) {
	r.x = a.x - b.x;
	r.y = a.y - b.y;
	r.z = a.z - b.z;
}

template <typename T> inline void sub(vec3<T> & r, const vec3<T> & v) {
	r.x -= v.x;
	r.y -= v.y;
	r.z -= v.z;
}

template <typename T> inline void mul(vec3<T> & r, const vec3<T> & v, T f) {
	r.x = v.x * f;
	r.y = v.y * f;
	r.z = v.z * f;
}

template <typename T> inline void mul(vec3<T> & r, T f) {
	r.x *= f;
	r.y *= f;
	r.z *= f;
}

template <typename T> inline void mul(vec3<T> & r, const vec3<T> & a, const vec3<T> & b) {
	r.x = a.x * b.x;
	r.y = a.y * b.y;
	r.z = a.z * b.z;
}

template <typename T> inline void mul(vec3<T> & r, const vec3<T> & v) {
	r.x *= v.x;
	r.y *= v.y;
	r.z *= v.z;
}

template <typename T> inline void div(vec3<T> & r, const vec3<T> & v, T f) {
	r.x = v.x / f;
	r.y = v.y / f;
	r.z = v.z / f;
}

template <typename T> inline void div(vec3<T> & r, T f) {
	r.x /= f;
	r.y /= f;
	r.z /= f;
}

template <typename T> inline void div(vec3<T> & r, const vec3<T> & a, const vec3<T> & b) {
	r.x = a.x / b.x;
	r.y = a.y / b.y;
	r.z = a.z / b.z;
}

template <typename T> inline void madd(vec3<T> & r, const vec3<T> & b, T c, const vec3<T> & a) {
	r.x = b.x * c + a.x;
	r.y = b.y * c + a.y;
	r.z = b.z * c + a.z;
}

template <typename T> inline void madd(vec3<T> & r, T c, const vec3<T> & a) {
	r.x = r.x * c + a.x;
	r.y = r.y * c + a.y;
	r.z = r.z * c + a.z;
}

// In a fixed-point type this and the other sums of products below are fused: rounded
// once, not once a product (hop/math/fused.h).
template <typename T> inline T length_squared(const vec3<T> & v) {
	if constexpr (is_fixed_scalar_v<T>) {
		using F = detail::fused<T>;
		return F::round(F::mul(v.x, v.x) + F::mul(v.y, v.y) + F::mul(v.z, v.z));
	} else
		return v.x * v.x + v.y * v.y + v.z * v.z;
}

template <typename T> inline T length_squared(const vec3<T> & a, const vec3<T> & b) {
	T dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
	if constexpr (is_fixed_scalar_v<T>) {
		using F = detail::fused<T>;
		return F::round(F::mul(dx, dx) + F::mul(dy, dy) + F::mul(dz, dz));
	} else
		return dx * dx + dy * dy + dz * dz;
}

namespace detail {
// |x| of a fixed16's raw bits, as unsigned so INT32_MIN has one.
inline uint32_t fixed16_mag(int32_t x) { return x < 0 ? 0u - static_cast<uint32_t>(x) : static_cast<uint32_t>(x); }

// The components' raw magnitudes OR-ed: the same top bit as their max, without compares.
inline uint32_t fixed16_mag(const vec3<fixed16> & v) {
	return fixed16_mag(v.x.raw) | fixed16_mag(v.y.raw) | fixed16_mag(v.z.raw);
}

// f·2^shift for shift >= 0, on the raw bits (as unsigned: `<<` on a negative is UB).
inline fixed16 fixed16_shl(fixed16 f, int shift) {
	return fixed16::from_raw(static_cast<int32_t>(static_cast<uint32_t>(f.raw) << shift));
}
inline void fixed16_shl(vec3<fixed16> & v, int shift) {
	v.x = fixed16_shl(v.x, shift);
	v.y = fixed16_shl(v.y, shift);
	v.z = fixed16_shl(v.z, shift);
}

// Index of m's highest set bit (0 for m == 0).
inline int fixed16_topbit(uint32_t m) {
#if defined(__GNUC__) || defined(__clang__)
	// unsigned long is at least 32 bits; unsigned int may be 16 (the 6502).
	if constexpr (sizeof(unsigned) >= sizeof(uint32_t))
		return m ? 31 - __builtin_clz(m) : 0;
	else
		return m ? 31 - (__builtin_clzl(m) - static_cast<int>(8 * (sizeof(unsigned long) - sizeof(uint32_t)))) : 0;
#else
	int top = 0;
	if (m >> 16) { m >>= 16; top += 16; }
	if (m >> 8) { m >>= 8; top += 8; }
	if (m >> 4) { m >>= 4; top += 4; }
	if (m >> 2) { m >>= 2; top += 2; }
	if (m >> 1) { top += 1; }
	return top;
#endif
}

// fixed16's length() squares first, so anything under ~4 mm (|v|² below one raw unit)
// comes out 0. A length is invariant under a uniform scale, so a short vector (every
// component under 0.5) has its largest component lifted into [32, 64) by a power of
// two (the squares' sum stays under 2^14) and the result shifted back down. Anything
// longer, unit vectors included, squares without losing much and takes the plain path.
inline fixed16 fixed16_length(const vec3<fixed16> & v) {
	const uint32_t m = fixed16_mag(v);
	if (m >> (fixed16::bits - 1))
		return scalar_traits<fixed16>::sqrt(length_squared(v));
	const int shift = fixed16::bits + 5 - fixed16_topbit(m);
	vec3<fixed16> s(v);
	fixed16_shl(s, shift);
	const int32_t l = scalar_traits<fixed16>::sqrt(length_squared(s)).raw;
	return fixed16::from_raw((l + (int32_t(1) << (shift - 1))) >> shift);
}
} // namespace detail

// In fixed16 this is exact down to a raw unit (see fixed16_length); the plain
// sqrt(length_squared) it replaces read every vector under ~4 mm as 0.
template <typename T> inline T length(const vec3<T> & v) {
	if constexpr (std::is_same_v<T, fixed16>)
		return detail::fixed16_length(v);
	else
		return scalar_traits<T>::sqrt(length_squared(v));
}

template <typename T> inline T length(const vec3<T> & a, const vec3<T> & b) {
	if constexpr (std::is_same_v<T, fixed16>)
		return detail::fixed16_length(vec3<T>(a.x - b.x, a.y - b.y, a.z - b.z));
	else
		return scalar_traits<T>::sqrt(length_squared(a, b));
}

namespace detail {
// The length a "can this be normalized?" guard compares, keeping fixed16's old floor:
// a vector under ~4 mm measures 0 and is refused. A direction from a few raw units is
// noise, and refusing it sends the caller to its better fallback normal; box piles
// churn without that. Everything that wants the amount itself uses length().
template <typename T> inline T guard_length(const vec3<T> & v) { return scalar_traits<T>::sqrt(length_squared(v)); }
} // namespace detail

// Exactly zero. Not length_squared(v) == 0, which in fixed16 squares away any
// component under ~0.004.
template <typename T> inline bool is_zero(const vec3<T> & v) { return v.x == T {} && v.y == T {} && v.z == T {}; }

template <typename T> inline T dot(const vec3<T> & a, const vec3<T> & b) {
	if constexpr (is_fixed_scalar_v<T>) {
		using F = detail::fused<T>;
		return F::round(F::mul(a.x, b.x) + F::mul(a.y, b.y) + F::mul(a.z, b.z));
	} else
		return a.x * b.x + a.y * b.y + a.z * b.z;
}

template <typename T> inline void cross(vec3<T> & r, const vec3<T> & a, const vec3<T> & b) {
	if constexpr (is_fixed_scalar_v<T>) {
		using F = detail::fused<T>;
		// r may alias a or b, so they are read first; each sum is finished before the
		// next is started, which keeps a narrow CPU's registers for one at a time.
		const T ax = a.x, ay = a.y, az = a.z, bx = b.x, by = b.y, bz = b.z;
		r.x = F::round(F::mul(ay, bz) - F::mul(az, by));
		r.y = F::round(F::mul(az, bx) - F::mul(ax, bz));
		r.z = F::round(F::mul(ax, by) - F::mul(ay, bx));
	} else {
		r.x = a.y * b.z - a.z * b.y;
		r.y = a.z * b.x - a.x * b.z;
		r.z = a.x * b.y - a.y * b.x;
	}
}

#if defined(__GNUC__) || defined(__clang__)
#define HOP_COLD __attribute__((cold, noinline))
#elif defined(_MSC_VER)
#define HOP_COLD __declspec(noinline)
#else
#define HOP_COLD
#endif

namespace detail {
// length() overflowed to inf on a finite vector (components past ~1e19 in float):
// divide by the largest component first so the squares stay finite.
template <typename T> HOP_COLD void normalize_overflowed(vec3<T> & r, const vec3<T> & v) {
	using tr = scalar_traits<T>;
	T m = tr::max_val(tr::abs(v.x), tr::max_val(tr::abs(v.y), tr::abs(v.z)));
	vec3<T> s { v.x / m, v.y / m, v.z / m };
	T l = tr::one() / length(s);
	r.set(s.x * l, s.y * l, s.z * l);
}

template <typename T> inline bool length_overflowed(T l) {
	if constexpr (is_fixed_scalar_v<T>)
		return false;
	else
		return std::isinf(l);
}
} // namespace detail

template <typename T> inline void normalize(vec3<T> & v) {
	T l = detail::guard_length(v);
	if (detail::length_overflowed(l)) {
		detail::normalize_overflowed(v, v);
	} else if (l > T {}) {
		l = scalar_traits<T>::one() / l;
		v.x *= l;
		v.y *= l;
		v.z *= l;
	}
}

template <typename T> inline void normalize(vec3<T> & r, const vec3<T> & v) {
	T l = detail::guard_length(v);
	if (detail::length_overflowed(l)) {
		detail::normalize_overflowed(r, v);
	} else if (l > T {}) {
		l = scalar_traits<T>::one() / l;
		r.x = v.x * l;
		r.y = v.y * l;
		r.z = v.z * l;
	} else {
		r.reset();
	}
}

template <typename T> inline bool normalize_carefully(vec3<T> & v, T epsilon) {
	T l = detail::guard_length(v);
	if (detail::length_overflowed(l)) {
		detail::normalize_overflowed(v, v);
		return true;
	}
	if (l > epsilon) {
		l = scalar_traits<T>::one() / l;
		v.x *= l;
		v.y *= l;
		v.z *= l;
		return true;
	}
	return false;
}

template <typename T> inline bool normalize_carefully(vec3<T> & r, const vec3<T> & v, T epsilon) {
	T l = detail::guard_length(v);
	if (detail::length_overflowed(l)) {
		detail::normalize_overflowed(r, v);
		return true;
	}
	if (l > epsilon) {
		l = scalar_traits<T>::one() / l;
		r.x = v.x * l;
		r.y = v.y * l;
		r.z = v.z * l;
		return true;
	}
	return false;
}

template <typename T> inline void lerp(vec3<T> & r, const vec3<T> & a, const vec3<T> & b, T t) {
	sub(r, b, a);
	mul(r, t);
	add(r, a);
}

} // namespace hop
