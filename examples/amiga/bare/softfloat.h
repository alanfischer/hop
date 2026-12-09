#pragma once

// The five single-precision helpers GCC calls for the bounce scene's setup in a
// -msoft-float build (num<T>(double) goes through float). A stock A1200 has no FPU,
// and the m68k Linux toolchain's libgcc helpers use FPU instructions (../README.md),
// so these stand in for them: IEEE 754 round-to-nearest-even, like the PC's float, so
// the scene starts from the same bits. Normal numbers and zeros only: no infinity,
// NaN or subnormal comes up in a scene's constants. test_softfloat.cpp checks them
// against the PC's hardware.
//
// Written as plain functions on raw bits so the host test can call them too.

#include <cstdint>

namespace sf {

constexpr uint32_t pack(uint32_t sign, int exp, uint32_t mant) { return sign << 31 | uint32_t(exp) << 23 | (mant & 0x7fffff); }

// sign, biased exponent e and a significand m whose leading 1 belongs at bit 26 (23
// fraction bits, then a guard, a round and a sticky bit), rounded to nearest-even.
inline uint32_t round_pack(uint32_t sign, int e, uint64_t m) {
	// Normalise so the leading 1 sits at bit 26.
	while (m >= (uint64_t(1) << 27)) {
		m = (m >> 1) | (m & 1);
		++e;
	}
	while (m && m < (uint64_t(1) << 26)) {
		m <<= 1;
		--e;
	}
	if (!m || e <= 0) return sign << 31; // zero (or underflow, flushed)
	const uint32_t low = uint32_t(m & 7);
	m >>= 3;
	if (low > 4 || (low == 4 && (m & 1))) {
		++m;
		if (m == (uint64_t(1) << 24)) {
			m >>= 1;
			++e;
		}
	}
	if (e >= 255) return sign << 31 | 0x7f800000; // infinity
	return pack(sign, e, uint32_t(m));
}

inline uint32_t add(uint32_t a, uint32_t b) {
	int ea = (a >> 23) & 0xff, eb = (b >> 23) & 0xff;
	if (!ea && !eb) return a & b & 0x80000000; // -0 only from -0 + -0
	if (!ea) return b;
	if (!eb) return a;
	uint64_t ma = (uint64_t((a & 0x7fffff) | 0x800000)) << 3, mb = (uint64_t((b & 0x7fffff) | 0x800000)) << 3;
	uint32_t sa = a >> 31, sb = b >> 31;
	if (ea < eb || (ea == eb && ma < mb)) {
		int t = ea; ea = eb; eb = t;
		uint64_t u = ma; ma = mb; mb = u;
		uint32_t s = sa; sa = sb; sb = s;
	}
	const int d = ea - eb;
	if (d >= 30) mb = mb ? 1 : 0;
	else if (d) mb = (mb >> d) | ((mb & ((uint64_t(1) << d) - 1)) ? 1 : 0);
	const uint64_t m = sa == sb ? ma + mb : ma - mb;
	if (!m) return 0;
	return round_pack(sa, ea, m);
}

inline uint32_t mul(uint32_t a, uint32_t b) {
	const uint32_t s = (a ^ b) >> 31;
	const int ea = (a >> 23) & 0xff, eb = (b >> 23) & 0xff;
	if (!ea || !eb) return s << 31;
	const uint64_t p = uint64_t((a & 0x7fffff) | 0x800000) * ((b & 0x7fffff) | 0x800000); // leading 1 at bit 46 or 47
	// Keep 27 bits above a sticky bit: shift the 2^46 bit down to 2^26.
	const uint64_t m = (p >> 20) | ((p & 0xfffff) ? 1 : 0);
	return round_pack(s, ea + eb - 127, m);
}

// a < b, for numbers that aren't NaN.
inline bool less(uint32_t a, uint32_t b) {
	if (((a | b) & 0x7fffffff) == 0) return false; // +0 == -0
	const bool na = a >> 31, nb = b >> 31;
	if (na != nb) return na;
	return na ? a > b : a < b;
}

// Toward zero.
inline int32_t to_int(uint32_t a) {
	const int e = int((a >> 23) & 0xff) - 127;
	if (e < 0) return 0;
	const uint32_t m = (a & 0x7fffff) | 0x800000;
	const uint32_t v = e >= 23 ? m << (e - 23) : m >> (23 - e); // no |a| ≥ 2^31 here
	return a >> 31 ? -int32_t(v) : int32_t(v);
}

inline uint32_t from_double(uint64_t d) {
	const uint32_t s = uint32_t(d >> 63);
	const int e = int((d >> 52) & 0x7ff);
	if (!e) return s << 31;
	const uint64_t f = (d & 0xfffffffffffffull) | (uint64_t(1) << 52); // leading 1 at bit 52
	const uint64_t m = (f >> 26) | ((f & 0x3ffffff) ? 1 : 0);           // to bit 26, with sticky
	return round_pack(s, e - 1023 + 127, m);
}

} // namespace sf
