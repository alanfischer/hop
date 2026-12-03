#pragma once

#include <cstdint>

namespace hop {

// Q12.12 fixed point: 12 integer bits, 12 fraction bits, 24 bits in all.
//
// Made for 8-bit targets (the 6502, where three-byte arithmetic is as natural as
// four), but its results are the same everywhere: the raw value is held in an
// int32_t and every operation wraps it to 24 bits, so a host run and a 6502 run of
// the same scene agree bit for bit. Range ±2048, resolution 1/4096 (~0.24 mm).
//
// Two choices differ from fixed16, both from running hop's scenes at 12 bits:
//   - multiply rounds to nearest. Truncation biases every v·dt toward −∞, which at
//     12 bits drains a bouncing body's energy (~0.5% of its height per bounce at a
//     16 ms step); rounding keeps it level.
//   - the traits' default epsilon is 4 raw units, not 1. Several tests compare
//     against epsilon·½, which must not round to zero (see scalar_traits<fixed12>).
//
// Integer arguments are int, which is 16 bits on the 6502: every conversion goes
// through int32_t so nothing overflows there.
struct fixed12 {
	struct raw_tag {};

	// Like float: `T x;` is left unset and `T x {}` is zero. Scratch arrays (T n[3])
	// then cost nothing until written, where zeroing each cost a memset on the 6502.
	int32_t raw;

	static constexpr int bits = 12;
	static constexpr int32_t one_raw = int32_t(1) << bits;
	static constexpr int32_t max_raw = (int32_t(1) << 23) - 1;
	static constexpr int32_t min_raw = -(int32_t(1) << 23);

	// Sign-extend from bit 23: the 24-bit two's-complement value of r. Shifted as
	// unsigned (a negative `<<` is UB); the arithmetic `>>` brings the sign back.
	static constexpr int32_t wrap(int32_t r) { return static_cast<int32_t>(static_cast<uint32_t>(r) << 8) >> 8; }
	static constexpr int32_t wrap64(int64_t r) { return wrap(static_cast<int32_t>(static_cast<uint32_t>(r))); }

	fixed12() = default;
	constexpr explicit fixed12(int32_t r, raw_tag) : raw(r) {}

	static constexpr fixed12 from_raw(int32_t r) { return fixed12(wrap(r), raw_tag {}); }
	static constexpr int32_t int_raw(int i) { return wrap(static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(i)) << bits)); }
	static constexpr fixed12 from_int(int i) { return fixed12(int_raw(i), raw_tag {}); }
	static constexpr fixed12 from_float(float f) { return from_raw(static_cast<int32_t>(f * one_raw + (f < 0 ? -0.5f : 0.5f))); }
	// m/1000 rounded to nearest.
	static constexpr fixed12 from_milli(int m) {
		const int64_t n = static_cast<int64_t>(m) * one_raw;
		return from_raw(static_cast<int32_t>((n + (n < 0 ? -500 : 500)) / 1000));
	}

	constexpr int to_int() const { return static_cast<int>(raw >> bits); }
	constexpr float to_float() const { return static_cast<float>(raw) / static_cast<float>(one_raw); }

	// a·b / 2^12, rounded to nearest (ties toward +∞).
	//
	// An 8-bit target can supply a faster routine with the same result by defining
	// HOP_FIXED12_MUL_RAW as its name (declared before this header): a 64-bit multiply
	// costs llvm-mos ~5,700 cycles, a table multiply under a thousand. See
	// examples/c64/fast_fixed12.h.
	static constexpr int32_t mul_raw(int32_t a, int32_t b) {
#if defined(HOP_FIXED12_MUL_RAW)
		if (!__builtin_is_constant_evaluated())
			return HOP_FIXED12_MUL_RAW(a, b);
#endif
		return wrap64((static_cast<int64_t>(a) * b + (int64_t(1) << (bits - 1))) >> bits);
	}
	// a·2^12 / b, truncated toward zero; division by zero saturates. A platform can
	// supply its own through HOP_FIXED12_DIV_RAW, as for the multiply.
	static constexpr int32_t div_raw(int32_t a, int32_t b) {
#if defined(HOP_FIXED12_DIV_RAW)
		if (!__builtin_is_constant_evaluated())
			return HOP_FIXED12_DIV_RAW(a, b);
#endif
		if (b == 0)
			return a >= 0 ? max_raw : min_raw;
		return wrap64(static_cast<int64_t>(a) * one_raw / b);
	}

	constexpr fixed12 operator+(fixed12 b) const { return from_raw(raw + b.raw); }
	constexpr fixed12 operator-(fixed12 b) const { return from_raw(raw - b.raw); }
	constexpr fixed12 operator-() const { return from_raw(-raw); }
	constexpr fixed12 operator*(fixed12 b) const { return fixed12(mul_raw(raw, b.raw), raw_tag {}); }
	constexpr fixed12 operator/(fixed12 b) const { return fixed12(div_raw(raw, b.raw), raw_tag {}); }
	constexpr fixed12 operator%(fixed12 b) const { return fixed12(raw % b.raw, raw_tag {}); }

	constexpr fixed12 & operator+=(fixed12 b) { return *this = *this + b; }
	constexpr fixed12 & operator-=(fixed12 b) { return *this = *this - b; }
	constexpr fixed12 & operator*=(fixed12 b) { return *this = *this * b; }
	constexpr fixed12 & operator/=(fixed12 b) { return *this = *this / b; }

	constexpr bool operator==(fixed12 b) const { return raw == b.raw; }
	constexpr bool operator!=(fixed12 b) const { return raw != b.raw; }
	constexpr bool operator<(fixed12 b) const { return raw < b.raw; }
	constexpr bool operator<=(fixed12 b) const { return raw <= b.raw; }
	constexpr bool operator>(fixed12 b) const { return raw > b.raw; }
	constexpr bool operator>=(fixed12 b) const { return raw >= b.raw; }

	// Integer literal support
	constexpr fixed12 operator+(int b) const { return *this + from_int(b); }
	constexpr fixed12 operator-(int b) const { return *this - from_int(b); }
	constexpr fixed12 operator*(int b) const { return from_raw(raw * static_cast<int32_t>(b)); }
	constexpr fixed12 operator/(int b) const { return b == 0 ? fixed12() : from_raw(raw / static_cast<int32_t>(b)); }

	constexpr bool operator==(int b) const { return raw == int_raw(b); }
	constexpr bool operator!=(int b) const { return raw != int_raw(b); }
	constexpr bool operator<(int b) const { return raw < int_raw(b); }
	constexpr bool operator<=(int b) const { return raw <= int_raw(b); }
	constexpr bool operator>(int b) const { return raw > int_raw(b); }
	constexpr bool operator>=(int b) const { return raw >= int_raw(b); }
};

// Commutative int ops
constexpr fixed12 operator+(int a, fixed12 b) { return fixed12::from_int(a) + b; }
constexpr fixed12 operator-(int a, fixed12 b) { return fixed12::from_int(a) - b; }
constexpr fixed12 operator*(int a, fixed12 b) { return b * a; }
constexpr fixed12 operator/(int a, fixed12 b) { return fixed12::from_int(a) / b; }

} // namespace hop
