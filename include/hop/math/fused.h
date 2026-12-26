#pragma once

// Fused sums of products for the fixed-point types: a0·b0 ± a1·b1 ± ..., each product
// kept whole and the sum rounded once to nearest (ties toward +∞, as hop/math/mixed.h
// rounds), then wrapped to the type's width as its arithmetic wraps.
//
// Rounding each product before adding them, as `a.x * b.x + a.y * b.y + a.z * b.z`
// does, costs a rounding step a product and makes the sum worse by up to a raw unit a
// product. Worse, fixed16's and fixed32's own multiply rounds down, so every sum of
// them was biased: a free spin in fixed16 lost a fifth of its rate in a minute
// (examples/headless_scalars.cpp), and keeps it to 2% rounded once to nearest.
//
// dot, cross, length_squared, the mat3 and quat products and the same-type dot3_as go
// through here in a fixed-point type; float and double keep the plain expressions, and
// their results.
//
//   using F = detail::fused<T>;
//   T d = F::round(F::mul(a.x, b.x) + F::mul(a.y, b.y) - F::mul(a.z, b.z));
//
// F::mul gives the exact product as an integer at least twice the raw width (an
// unsigned one: the sums wrap, which C++ defines only for unsigned integers, and the
// bits the result keeps come out the same as with no wrap at all). Integer arithmetic
// only, so the result is the same on every platform.
//
// A target whose compiler makes a slow job of the wide product can supply its own:
// HOP_FIXED12_MUL_FULL (raw a, raw b, the exact signed 64-bit product), declared
// before this header, as for the types' own multiply hooks. For fixed16 a target can
// supply the whole thing as HOP_FIXED16_FUSED, a struct with an `acc` type (with + and
// −, value-initialized to zero), `acc mul(int32_t a, int32_t b)` on raws and
// `int32_t round(acc)` giving the raw result (examples/amiga/fast_fixed16_68020.h).

#include <cstdint>
#include <hop/scalar_traits.h>

namespace hop {
namespace detail {

template <typename T> struct fused;

template <> struct fused<fixed8> {
	using acc = uint32_t; // a product is at most 2^30
	static acc mul(fixed8 a, fixed8 b) { return static_cast<uint32_t>(int32_t(a.raw) * int32_t(b.raw)); }
	// Bits 8 to 23 of the sum plus a half: what fixed8::mul_raw keeps of one product.
	static fixed8 round(acc s) { return fixed8::from_raw(static_cast<int32_t>((s + (uint32_t(1) << (fixed8::bits - 1))) >> fixed8::bits)); }
};

template <> struct fused<fixed12> {
	using acc = uint64_t;
	static acc mul(fixed12 a, fixed12 b) {
#if defined(HOP_FIXED12_MUL_FULL)
		return static_cast<uint64_t>(HOP_FIXED12_MUL_FULL(a.raw, b.raw));
#else
		return static_cast<uint64_t>(int64_t(a.raw) * b.raw);
#endif
	}
	static fixed12 round(acc s) { return fixed12::from_raw(static_cast<int32_t>(static_cast<uint32_t>((s + (uint64_t(1) << (fixed12::bits - 1))) >> fixed12::bits))); }
};

#if defined(HOP_FIXED16_FUSED)
template <> struct fused<fixed16> {
	using acc = HOP_FIXED16_FUSED::acc;
	static acc mul(fixed16 a, fixed16 b) { return HOP_FIXED16_FUSED::mul(a.raw, b.raw); }
	static fixed16 round(acc s) { return fixed16::from_raw(HOP_FIXED16_FUSED::round(s)); }
};
#else
template <> struct fused<fixed16> {
	using acc = uint64_t;
	static acc mul(fixed16 a, fixed16 b) { return static_cast<uint64_t>(int64_t(a.raw) * b.raw); }
	static fixed16 round(acc s) { return fixed16::from_raw(static_cast<int32_t>(static_cast<uint32_t>((s + (uint64_t(1) << (fixed16::bits - 1))) >> fixed16::bits))); }
};
#endif

template <> struct fused<fixed32> {
#if defined(__SIZEOF_INT128__) && !defined(HOP_FIXED32_PORTABLE)
	using acc = unsigned __int128;
	static acc mul(fixed32 a, fixed32 b) { return static_cast<acc>(static_cast<__int128>(a.raw) * b.raw); }
	static fixed32 round(acc s) { return fixed32::from_raw(static_cast<int64_t>(static_cast<uint64_t>((s + (acc(1) << (fixed32::bits - 1))) >> fixed32::bits))); }
#else
	// Two's complement in two halves, for compilers without __int128 (as fixed32.h).
	struct acc {
		uint64_t hi = 0, lo = 0;
		acc operator+(acc b) const {
			acc r;
			r.lo = lo + b.lo;
			r.hi = hi + b.hi + (r.lo < lo ? 1 : 0);
			return r;
		}
		acc operator-(acc b) const {
			acc r;
			r.lo = lo - b.lo;
			r.hi = hi - b.hi - (lo < b.lo ? 1 : 0);
			return r;
		}
	};
	static acc mul(fixed32 a, fixed32 b) {
		acc r;
		smul128(a.raw, b.raw, r.hi, r.lo);
		return r;
	}
	static fixed32 round(acc s) {
		acc half;
		half.lo = uint64_t(1) << (fixed32::bits - 1);
		s = s + half;
		return fixed32::from_raw(static_cast<int64_t>((s.hi << 32) | (s.lo >> 32)));
	}
#endif
};

} // namespace detail
} // namespace hop
