#pragma once

#include <cstdint>

namespace hop {

// Q8.8 fixed point: 8 integer bits, 8 fraction bits, 16 bits in all.
//
// fixed12's design at half the bytes, for 8-bit targets where every byte moved costs:
// the raw value is an int16_t, every operation wraps it to 16 bits, and the results
// are the same on every platform, so a host run and a 6502 run of the same scene agree
// bit for bit. Range ±128, resolution 1/256 (~3.9 mm). Multiply rounds to nearest,
// ties toward +∞, as fixed12's does; divide truncates toward zero and saturates on
// zero; the square root is the exact floor. No operation needs more than 32 bits.
//
// It suits a small scene: hop::lite's bounce scene (a 6 m room) runs in it, though it
// needs shorter steps than fixed12 to stay stable for minutes (150 ms, against
// 200 ms: see examples/c64). The full simulator's defaults (scalar_traits) assume
// more range than ±128 gives in places; prefer fixed12 there.
//
// Integer arguments are int, which is 16 bits on the 6502: products go through
// int32_t so nothing overflows there.
struct fixed8 {
	struct raw_tag {};

	// Like float: `T x;` is left unset and `T x {}` is zero.
	int16_t raw;

	static constexpr int bits = 8;
	static constexpr int32_t one_raw = int32_t(1) << bits;
	static constexpr int32_t max_raw = 32767;
	static constexpr int32_t min_raw = -32768;

	// The 16-bit two's-complement value of r.
	static constexpr int16_t wrap(int32_t r) { return static_cast<int16_t>(static_cast<uint16_t>(static_cast<uint32_t>(r))); }

	fixed8() = default;
	constexpr explicit fixed8(int32_t r, raw_tag) : raw(wrap(r)) {}

	static constexpr fixed8 from_raw(int32_t r) { return fixed8(r, raw_tag {}); }
	static constexpr int32_t int_raw(int i) { return wrap(static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(i)) << bits)); }
	static constexpr fixed8 from_int(int i) { return fixed8(int_raw(i), raw_tag {}); }
	static constexpr fixed8 from_float(float f) { return from_raw(static_cast<int32_t>(f * one_raw + (f < 0 ? -0.5f : 0.5f))); }
	// m/1000 rounded to nearest.
	static constexpr fixed8 from_milli(int m) {
		const int32_t n = static_cast<int32_t>(m) * one_raw;
		return from_raw((n + (n < 0 ? -500 : 500)) / 1000);
	}

	constexpr int to_int() const { return raw >> bits; }
	constexpr float to_float() const { return static_cast<float>(raw) / static_cast<float>(one_raw); }

	// a·b / 2^8, rounded to nearest (ties toward +∞), wrapped to 16 bits.
	//
	// An 8-bit target can supply a faster routine with the same result by defining
	// HOP_FIXED8_MUL_RAW as its name (int16_t a, int16_t b → int16_t), declared before
	// this header: see examples/c64/fast_fixed8.h.
	static constexpr int32_t mul_raw(int32_t a, int32_t b) {
#if defined(HOP_FIXED8_MUL_RAW)
		if (!__builtin_is_constant_evaluated())
			return HOP_FIXED8_MUL_RAW(static_cast<int16_t>(a), static_cast<int16_t>(b));
#endif
		return wrap((a * b + (int32_t(1) << (bits - 1))) >> bits);
	}
	// a·2^8 / b, truncated toward zero, wrapped to 16 bits; division by zero
	// saturates. A platform can supply its own through HOP_FIXED8_DIV_RAW.
	static constexpr int32_t div_raw(int32_t a, int32_t b) {
#if defined(HOP_FIXED8_DIV_RAW)
		if (!__builtin_is_constant_evaluated())
			return HOP_FIXED8_DIV_RAW(static_cast<int16_t>(a), static_cast<int16_t>(b));
#endif
		if (b == 0)
			return a >= 0 ? max_raw : min_raw;
		return wrap(a * one_raw / b);
	}

	constexpr fixed8 operator+(fixed8 b) const { return from_raw(int32_t(raw) + b.raw); }
	constexpr fixed8 operator-(fixed8 b) const { return from_raw(int32_t(raw) - b.raw); }
	constexpr fixed8 operator-() const { return from_raw(-int32_t(raw)); }
	constexpr fixed8 operator*(fixed8 b) const { return fixed8(mul_raw(raw, b.raw), raw_tag {}); }
	constexpr fixed8 operator/(fixed8 b) const { return fixed8(div_raw(raw, b.raw), raw_tag {}); }
	constexpr fixed8 operator%(fixed8 b) const { return fixed8(raw % b.raw, raw_tag {}); }

	constexpr fixed8 & operator+=(fixed8 b) { return *this = *this + b; }
	constexpr fixed8 & operator-=(fixed8 b) { return *this = *this - b; }
	constexpr fixed8 & operator*=(fixed8 b) { return *this = *this * b; }
	constexpr fixed8 & operator/=(fixed8 b) { return *this = *this / b; }

	constexpr bool operator==(fixed8 b) const { return raw == b.raw; }
	constexpr bool operator!=(fixed8 b) const { return raw != b.raw; }
	constexpr bool operator<(fixed8 b) const { return raw < b.raw; }
	constexpr bool operator<=(fixed8 b) const { return raw <= b.raw; }
	constexpr bool operator>(fixed8 b) const { return raw > b.raw; }
	constexpr bool operator>=(fixed8 b) const { return raw >= b.raw; }

	// Integer literal support
	constexpr fixed8 operator+(int b) const { return *this + from_int(b); }
	constexpr fixed8 operator-(int b) const { return *this - from_int(b); }
	constexpr fixed8 operator*(int b) const { return from_raw(int32_t(raw) * b); }
	constexpr fixed8 operator/(int b) const { return b == 0 ? fixed8(0, raw_tag {}) : from_raw(int32_t(raw) / b); }

	constexpr bool operator==(int b) const { return raw == int_raw(b); }
	constexpr bool operator!=(int b) const { return raw != int_raw(b); }
	constexpr bool operator<(int b) const { return raw < int_raw(b); }
	constexpr bool operator<=(int b) const { return raw <= int_raw(b); }
	constexpr bool operator>(int b) const { return raw > int_raw(b); }
	constexpr bool operator>=(int b) const { return raw >= int_raw(b); }
};

// Commutative int ops
constexpr fixed8 operator+(int a, fixed8 b) { return fixed8::from_int(a) + b; }
constexpr fixed8 operator-(int a, fixed8 b) { return fixed8::from_int(a) - b; }
constexpr fixed8 operator*(int a, fixed8 b) { return b * a; }
constexpr fixed8 operator/(int a, fixed8 b) { return fixed8::from_int(a) / b; }

} // namespace hop
