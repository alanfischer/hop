#pragma once

#include <cstdint>

namespace hop {

struct fixed16 {
	struct raw_tag {};

	// Like float: `T x;` is left unset and `T x {}` is zero. Scratch arrays (T n[3])
	// then cost nothing until written, where zeroing each cost a memset on the 6502.
	int32_t raw;

	static constexpr int bits = 16;
	static constexpr int32_t one_raw = int32_t(1) << bits; // int may be 16 bits

	fixed16() = default;
	constexpr explicit fixed16(int32_t r, raw_tag) : raw(r) {}

	static constexpr fixed16 from_raw(int32_t r) { return fixed16(r, raw_tag {}); }
	// i·2^bits as a raw value. Shift as unsigned: `i << bits` is UB for negative i
	// (UBSan-fatal in debug); the unsigned bit pattern is identical. Shared by from_int
	// and the integer comparison operators so the conversion lives in one place.
	static constexpr int32_t int_raw(int i) { return static_cast<int32_t>(static_cast<uint32_t>(i) << bits); }
	static constexpr fixed16 from_int(int i) { return from_raw(int_raw(i)); }
	static constexpr fixed16 from_float(float f) { return from_raw(static_cast<int32_t>(f * one_raw)); }
	static constexpr fixed16 from_milli(int m) {
		// m·2^32 via multiply (a negative `<< 32` is UB); the trailing >> is a value shift.
		return from_raw(static_cast<int32_t>((static_cast<int64_t>(m) * (static_cast<int64_t>(1) << 32) / 1000) >> bits));
	}

	constexpr int to_int() const { return raw >> bits; }
	constexpr float to_float() const { return static_cast<float>(raw) / static_cast<float>(one_raw); }

	// Arithmetic operators
	constexpr fixed16 operator+(fixed16 b) const { return from_raw(raw + b.raw); }
	constexpr fixed16 operator-(fixed16 b) const { return from_raw(raw - b.raw); }
	constexpr fixed16 operator-() const { return from_raw(-raw); }

	// a·b / 2^16, truncated toward −∞: the middle 32 bits of the 64-bit product.
	//
	// A target can supply a faster routine with the same result by defining
	// HOP_FIXED16_MUL_RAW as its name (declared before this header): GCC builds the
	// 64-bit product on a 68020 from three multiply instructions, where the CPU has a
	// single 32×32→64 one. See examples/amiga/fast_fixed16_68020.h.
	static constexpr int32_t mul_raw(int32_t a, int32_t b) {
#if defined(HOP_FIXED16_MUL_RAW)
		if (!__builtin_is_constant_evaluated())
			return HOP_FIXED16_MUL_RAW(a, b);
#endif
		return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> bits);
	}

	constexpr fixed16 operator*(fixed16 b) const { return from_raw(mul_raw(raw, b.raw)); }

	constexpr fixed16 operator/(fixed16 b) const {
		if (b.raw == 0)
			return (raw >= 0) ? from_raw(INT32_MAX) : from_raw(INT32_MIN);
		// Shift the dividend as unsigned (a negative `<< 32` is UB); the bit pattern is raw·2^32.
		int64_t num = static_cast<int64_t>(static_cast<uint64_t>(static_cast<int64_t>(raw)) << 32);
		return from_raw(static_cast<int32_t>((num / b.raw) >> bits));
	}

	constexpr fixed16 operator%(fixed16 b) const { return from_raw(raw % b.raw); }

	constexpr fixed16 & operator+=(fixed16 b) {
		raw += b.raw;
		return *this;
	}
	constexpr fixed16 & operator-=(fixed16 b) {
		raw -= b.raw;
		return *this;
	}
	constexpr fixed16 & operator*=(fixed16 b) {
		*this = *this * b;
		return *this;
	}
	constexpr fixed16 & operator/=(fixed16 b) {
		*this = *this / b;
		return *this;
	}

	// Comparison operators
	constexpr bool operator==(fixed16 b) const { return raw == b.raw; }
	constexpr bool operator!=(fixed16 b) const { return raw != b.raw; }
	constexpr bool operator<(fixed16 b) const { return raw < b.raw; }
	constexpr bool operator<=(fixed16 b) const { return raw <= b.raw; }
	constexpr bool operator>(fixed16 b) const { return raw > b.raw; }
	constexpr bool operator>=(fixed16 b) const { return raw >= b.raw; }

	// Integer literal support
	constexpr fixed16 operator+(int b) const { return *this + from_int(b); }
	constexpr fixed16 operator-(int b) const { return *this - from_int(b); }
	constexpr fixed16 operator*(int b) const { return from_raw(raw * b); }
	constexpr fixed16 operator/(int b) const {
		if (b == 0)
			return from_raw(0);
		return from_raw(raw / b);
	}

	constexpr bool operator==(int b) const { return raw == int_raw(b); }
	constexpr bool operator!=(int b) const { return raw != int_raw(b); }
	constexpr bool operator<(int b) const { return raw < int_raw(b); }
	constexpr bool operator<=(int b) const { return raw <= int_raw(b); }
	constexpr bool operator>(int b) const { return raw > int_raw(b); }
	constexpr bool operator>=(int b) const { return raw >= int_raw(b); }
};

// Commutative int ops
constexpr fixed16 operator+(int a, fixed16 b) { return fixed16::from_int(a) + b; }
constexpr fixed16 operator-(int a, fixed16 b) { return fixed16::from_int(a) - b; }
constexpr fixed16 operator*(int a, fixed16 b) { return fixed16::from_raw(a * b.raw); }
constexpr fixed16 operator/(int a, fixed16 b) { return fixed16::from_int(a) / b; }

} // namespace hop
