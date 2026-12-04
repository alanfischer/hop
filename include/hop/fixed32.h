#pragma once

#include <cstdint>

#if defined(_MSC_VER)
#include <intrin.h>
#endif

namespace hop {
namespace detail {

// Platform-specific 128-bit helpers for Q32.32 arithmetic.
// All other fixed32 code goes through these two functions instead of spelling
// out __int128 or MSVC intrinsics directly.

	// The full 128-bit product of two 64-bit values, unsigned.
	inline constexpr void umul128(uint64_t a, uint64_t b, uint64_t & hi, uint64_t & lo) noexcept {
		const uint64_t a0 = a & 0xFFFFFFFFu, a1 = a >> 32, b0 = b & 0xFFFFFFFFu, b1 = b >> 32;
		const uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
		const uint64_t mid = (p00 >> 32) + (p01 & 0xFFFFFFFFu) + (p10 & 0xFFFFFFFFu);
		lo = (mid << 32) | (p00 & 0xFFFFFFFFu);
		hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
	}

	// The full 128-bit product of two 64-bit values, signed (two's complement): the
	// unsigned product of their bit patterns, corrected by subtracting b·2^64 if a < 0
	// and a·2^64 if b < 0 (mod 2^128). Portable, and shared with hop/math/mixed.h.
	inline constexpr void smul128(int64_t a, int64_t b, uint64_t & hi, uint64_t & lo) noexcept {
		umul128(static_cast<uint64_t>(a), static_cast<uint64_t>(b), hi, lo);
		if (a < 0)
			hi -= static_cast<uint64_t>(b);
		if (b < 0)
			hi -= static_cast<uint64_t>(a);
	}

#if defined(__SIZEOF_INT128__) && !defined(HOP_FIXED32_PORTABLE)
	using i128 = __int128;

	inline constexpr int64_t mul_shr32(int64_t a, int64_t b) noexcept {
		return static_cast<int64_t>((i128(a) * b) >> 32);
	}
	inline constexpr int64_t shl32_div(int64_t a, int64_t b) noexcept {
		// Shift as unsigned: left-shifting a negative signed value is UB (pre-C++20)
		// and trips UBSan. The unsigned bit pattern reinterpreted as signed equals
		// a · 2^32 in two's complement, which is what we want.
		i128 num = static_cast<i128>(static_cast<unsigned __int128>(a) << 32);
		return static_cast<int64_t>(num / b);
	}

#elif defined(_MSC_VER) && !defined(HOP_FIXED32_PORTABLE)
	// _mul128: VS2005+  _div128: VS2019+ (both x64/ARM64 only)
	inline int64_t mul_shr32(int64_t a, int64_t b) noexcept {
		int64_t h;
		uint64_t l = static_cast<uint64_t>(_mul128(a, b, &h));
		return static_cast<int64_t>((static_cast<uint64_t>(h) << 32) | (l >> 32));
	}
	inline int64_t shl32_div(int64_t a, int64_t b) noexcept {
		int64_t rem;
		return _div128(a >> 32, static_cast<uint64_t>(a) << 32, b, &rem);
	}

#else
	// Portable fallback in 64-bit pieces, for compilers with neither (32-bit MSVC, the
	// 6502's llvm-mos). Same results as the __int128 path, bit for bit, and much slower.
	// Define HOP_FIXED32_PORTABLE to use it anyway (the tests do, to check it).

	// (a·b) >> 32 of the signed 128-bit product, truncated to 64 bits: as __int128 does.
	inline constexpr int64_t mul_shr32(int64_t a, int64_t b) noexcept {
		uint64_t hi = 0, lo = 0;
		smul128(a, b, hi, lo);
		return static_cast<int64_t>((hi << 32) | (lo >> 32));
	}

	// (a·2^32) / b, truncated toward zero, low 64 bits: as __int128 does. b != 0.
	inline constexpr int64_t shl32_div(int64_t a, int64_t b) noexcept {
		const bool neg = (a < 0) != (b < 0);
		const uint64_t ua = a < 0 ? 0 - static_cast<uint64_t>(a) : static_cast<uint64_t>(a);
		const uint64_t ub = b < 0 ? 0 - static_cast<uint64_t>(b) : static_cast<uint64_t>(b);
		// Dividend |a|·2^32 as 128 bits (nhi:nlo); restoring division, one bit a step.
		const uint64_t nhi = ua >> 32, nlo = ua << 32;
		uint64_t qhi = 0, qlo = 0, rem = 0;
		for (int i = 127; i >= 0; --i) {
			const uint64_t bit = i >= 64 ? (nhi >> (i - 64)) & 1 : (nlo >> i) & 1;
			const bool carry = (rem >> 63) != 0;
			rem = (rem << 1) | bit;
			if (carry || rem >= ub) {
				rem -= ub;
				if (i >= 64)
					qhi |= uint64_t(1) << (i - 64);
				else
					qlo |= uint64_t(1) << i;
			}
		}
		(void)qhi; // only the low 64 bits of the quotient survive the cast
		return static_cast<int64_t>(neg ? 0 - qlo : qlo);
	}
#endif

} // namespace detail

struct fixed32 {
	struct raw_tag {};

	// Like float: `T x;` is left unset and `T x {}` is zero. Scratch arrays (T n[3])
	// then cost nothing until written, where zeroing each cost a memset on the 6502.
	int64_t raw;

	static constexpr int bits = 32;
	static constexpr int64_t one_raw = 1LL << bits;

	fixed32() = default;
	constexpr explicit fixed32(int64_t r, raw_tag) : raw(r) {}

	static constexpr fixed32 from_raw(int64_t r) { return fixed32(r, raw_tag {}); }
	// i·2^bits as a raw value. Shift as unsigned: `i << bits` is UB for negative i
	// (UBSan-fatal in debug); the unsigned bit pattern is identical. Shared by from_int
	// and the integer comparison operators so the conversion lives in one place.
	static constexpr int64_t int_raw(int i) { return static_cast<int64_t>(static_cast<uint64_t>(static_cast<int64_t>(i)) << bits); }
	static constexpr fixed32 from_int(int i) { return from_raw(int_raw(i)); }
	static constexpr fixed32 from_float(float f) { return from_raw(static_cast<int64_t>(f * one_raw)); }
	// INT_MAX * 2^32 < INT64_MAX, so plain int64 arithmetic suffices here.
	static constexpr fixed32 from_milli(int m) {
		return from_raw(static_cast<int64_t>(m) * one_raw / 1000);
	}

	constexpr int to_int() const { return static_cast<int>(raw >> bits); }
	constexpr float to_float() const { return static_cast<float>(raw) / static_cast<float>(one_raw); }

	// Arithmetic operators
	constexpr fixed32 operator+(fixed32 b) const { return from_raw(raw + b.raw); }
	constexpr fixed32 operator-(fixed32 b) const { return from_raw(raw - b.raw); }
	constexpr fixed32 operator-() const { return from_raw(-raw); }

	constexpr fixed32 operator*(fixed32 b) const { return from_raw(detail::mul_shr32(raw, b.raw)); }

	constexpr fixed32 operator/(fixed32 b) const {
		if (b.raw == 0)
			return (raw >= 0) ? from_raw(INT64_MAX) : from_raw(INT64_MIN);
		return from_raw(detail::shl32_div(raw, b.raw));
	}

	constexpr fixed32 operator%(fixed32 b) const { return from_raw(raw % b.raw); }

	constexpr fixed32 & operator+=(fixed32 b) {
		raw += b.raw;
		return *this;
	}
	constexpr fixed32 & operator-=(fixed32 b) {
		raw -= b.raw;
		return *this;
	}
	constexpr fixed32 & operator*=(fixed32 b) {
		*this = *this * b;
		return *this;
	}
	constexpr fixed32 & operator/=(fixed32 b) {
		*this = *this / b;
		return *this;
	}

	// Comparison operators
	constexpr bool operator==(fixed32 b) const { return raw == b.raw; }
	constexpr bool operator!=(fixed32 b) const { return raw != b.raw; }
	constexpr bool operator<(fixed32 b) const { return raw < b.raw; }
	constexpr bool operator<=(fixed32 b) const { return raw <= b.raw; }
	constexpr bool operator>(fixed32 b) const { return raw > b.raw; }
	constexpr bool operator>=(fixed32 b) const { return raw >= b.raw; }

	// Integer literal support
	constexpr fixed32 operator+(int b) const { return *this + from_int(b); }
	constexpr fixed32 operator-(int b) const { return *this - from_int(b); }
	constexpr fixed32 operator*(int b) const { return from_raw(raw * b); }
	constexpr fixed32 operator/(int b) const {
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
constexpr fixed32 operator+(int a, fixed32 b) { return fixed32::from_int(a) + b; }
constexpr fixed32 operator-(int a, fixed32 b) { return fixed32::from_int(a) - b; }
constexpr fixed32 operator*(int a, fixed32 b) { return fixed32::from_raw(a * b.raw); }
constexpr fixed32 operator/(int a, fixed32 b) { return fixed32::from_int(a) / b; }

} // namespace hop
