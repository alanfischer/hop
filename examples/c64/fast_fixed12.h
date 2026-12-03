#pragma once

// Fast fixed12 arithmetic for the 6502, plugged into hop::fixed12 through its
// HOP_FIXED12_MUL_RAW / _DIV_RAW / _SQRT_RAW hooks (build.sh shows the flags). The
// divide and square root are assembly only (fast_fixed12_6502.s); the multiply also
// has a C twin, fast_mul12_c, which the host tests check against fixed12.
//
// The multiply: the product of the 24-bit magnitudes from nine
// 8×8 multiplies, each two lookups in a quarter-square table (a·b = f(a+b) − f(|a−b|),
// f(n) = ⌊n²/4⌋), instead of llvm-mos's general 64-bit multiply. Bit-identical to
// fixed12::mul_raw, rounding included (test_fast_fixed12.cpp checks it on the host).
//
// Use it by compiling with -DHOP_FIXED12_MUL_RAW=fast_mul12 and including this header
// first; fixed12.h then calls it for every multiply. On the 6502 fast_mul12 is the
// assembly version in fast_fixed12_6502.s (link it in); fast_mul12_c is the same
// thing in C, for other targets and to check the assembly against.

#include <stdint.h>

namespace fast_mul12_detail {

// ⌊n²/4⌋ for n = 0..510, built at compile time (1 KB).
struct quarter_squares {
	uint16_t v[511];
	constexpr quarter_squares() : v {} {
		for (uint32_t n = 0; n < 511; ++n)
			v[n] = static_cast<uint16_t>(n * n / 4);
	}
};
inline constexpr quarter_squares qs {};

inline uint16_t mul8(uint8_t a, uint8_t b) {
	const uint8_t d = a > b ? static_cast<uint8_t>(a - b) : static_cast<uint8_t>(b - a);
	return static_cast<uint16_t>(qs.v[static_cast<uint16_t>(a) + b] - qs.v[d]);
}

} // namespace fast_mul12_detail

// a·b / 2^12, rounded to nearest (ties toward +∞), wrapped to 24 bits; a and b are
// 24-bit values held in int32_t, as fixed12 keeps them.
inline int32_t fast_mul12_c(int32_t a, int32_t b) {
	using fast_mul12_detail::mul8;
	const bool neg = (a < 0) != (b < 0);
	const uint32_t ua = a < 0 ? 0u - static_cast<uint32_t>(a) : static_cast<uint32_t>(a);
	const uint32_t ub = b < 0 ? 0u - static_cast<uint32_t>(b) : static_cast<uint32_t>(b);
	const uint8_t a0 = static_cast<uint8_t>(ua), a1 = static_cast<uint8_t>(ua >> 8), a2 = static_cast<uint8_t>(ua >> 16);
	const uint8_t b0 = static_cast<uint8_t>(ub), b1 = static_cast<uint8_t>(ub >> 8), b2 = static_cast<uint8_t>(ub >> 16);
	// Column sums of the byte products: |a·b| = Σ col_k · 2^(8k).
	const uint32_t col0 = mul8(a0, b0);
	const uint32_t col1 = static_cast<uint32_t>(mul8(a0, b1)) + mul8(a1, b0);
	const uint32_t col2 = static_cast<uint32_t>(mul8(a0, b2)) + mul8(a1, b1) + mul8(a2, b0);
	const uint32_t col3 = static_cast<uint32_t>(mul8(a1, b2)) + mul8(a2, b1);
	const uint32_t col4 = mul8(a2, b2);
	// Round |a·b|/2^12: half up for a positive product. For a negative one, ties go
	// toward +∞ too, which in magnitude is down: add 2047 instead of 2048.
	const uint32_t low = col0 + (col1 << 8) + (neg ? 2047u : 2048u);
	const uint32_t r = (low >> 12) + (col2 << 4) + (col3 << 12) + (col4 << 20);
	const uint32_t s = neg ? 0u - r : r;
	// Wrap to 24 bits, sign-extended.
	return static_cast<int32_t>(s << 8) >> 8;
}

#if defined(__mos__) && !defined(FAST_MUL12_IN_C)
extern "C" int32_t fast_mul12_6502(int32_t a, int32_t b);
inline int32_t fast_mul12(int32_t a, int32_t b) { return fast_mul12_6502(a, b); }
#else
inline int32_t fast_mul12(int32_t a, int32_t b) { return fast_mul12_c(a, b); }
#endif

#if defined(__mos__)
// a·2^12 / b truncated toward zero, saturating on b = 0, wrapped to 24 bits: as
// fixed12::div_raw. Restoring division, about 3,000 cycles against ~4,600 for
// llvm-mos's 64-bit divide.
extern "C" int32_t fast_div12_6502(int32_t a, int32_t b);
inline int32_t fast_div12(int32_t a, int32_t b) { return fast_div12_6502(a, b); }

// floor(√(raw·2^12)), 0 for raw ≤ 0: as scalar_traits<fixed12>::sqrt's raw result.
extern "C" int32_t fast_sqrt12_6502(int32_t raw);
inline int32_t fast_sqrt12(int32_t raw) { return raw <= 0 ? 0 : fast_sqrt12_6502(raw); }
#endif
