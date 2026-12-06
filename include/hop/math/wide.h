#pragma once

// Float lanes for the coloured contact solver (simulator_config::contact_order): a few
// operations on 4 or 8 floats at once, picked at compile time from what the target has.
//
//   AVX2  (__AVX2__, e.g. -mavx2, /arch:AVX2)  8 lanes
//   SSE2  (every x86-64 compiler)               4 lanes
//   other, or HOP_NO_SIMD defined               none: the solver takes its scalar path
//
// Every operation here is one IEEE operation per lane (+, -, *, /, sqrt, compare,
// select), so a lane computes exactly what the scalar code it stands in for computes,
// and the solver's results do not depend on the width. That holds only while the
// compiler does not fuse the scalar code's multiplies and adds (-ffp-contract=off, or a
// target without FMA), the same condition float results already need to match across
// machines.
//
// A lane type L is what the solver's rotating-contact kernel is written against (see
// simulator::rot_normal_blocks): L::vec holds a value in the position scalar for each lane,
// L::svec one in the rotation scalar, and every operation acts lane by lane. lanes (below)
// is the SIMD one; one<T, Q> is the same operations on a single lane in any scalar
// type, which the kernel runs where there is no SIMD, for every other scalar type, and
// for the contacts it must solve one at a time. Each operation of one<float, float> is
// the IEEE operation the SIMD lanes do, so the kernel's results do not depend on which
// lane type ran it.

#include <hop/math/mixed.h>
#include <hop/math/vec3.h>
#include <hop/scalar_traits.h>
#include <type_traits>

#if !defined(HOP_NO_SIMD) && defined(__AVX2__)
#include <immintrin.h>
#define HOP_WIDE_LANES 8
#elif !defined(HOP_NO_SIMD) && (defined(__SSE2__) || defined(_M_X64) || (defined(_M_IX86_FP) && _M_IX86_FP >= 2))
#include <emmintrin.h>
#define HOP_WIDE_LANES 4
#else
#define HOP_WIDE_LANES 0
#endif

namespace hop {
namespace wide {

#if HOP_WIDE_LANES > 0
// Six consecutive floats (a solver body's velocity and spin) for 4 lanes: floats 0-3 by
// one 16-byte access per lane and a 4x4 transpose, floats 4-5 by one 8-byte access. The
// loads take the shapes the stores leave, so a body read just after it was written is
// forwarded from the store rather than waiting on it (a load that straddles two stores
// cannot be).
struct quad {
	static __m128 load2(const char * p) { return _mm_castpd_ps(_mm_load_sd(reinterpret_cast<const double *>(p))); }
	static void load6(const char * base, const int * off, __m128 (&out)[6]) {
		__m128 a0 = _mm_loadu_ps(reinterpret_cast<const float *>(base + off[0]));
		__m128 a1 = _mm_loadu_ps(reinterpret_cast<const float *>(base + off[1]));
		__m128 a2 = _mm_loadu_ps(reinterpret_cast<const float *>(base + off[2]));
		__m128 a3 = _mm_loadu_ps(reinterpret_cast<const float *>(base + off[3]));
		_MM_TRANSPOSE4_PS(a0, a1, a2, a3);
		const __m128 b01 = _mm_unpacklo_ps(load2(base + off[0] + 16), load2(base + off[1] + 16)); // y0 y1 z0 z1
		const __m128 b23 = _mm_unpacklo_ps(load2(base + off[2] + 16), load2(base + off[3] + 16)); // y2 y3 z2 z3
		out[0] = a0;
		out[1] = a1;
		out[2] = a2;
		out[3] = a3;
		out[4] = _mm_movelh_ps(b01, b23);
		out[5] = _mm_movehl_ps(b23, b01);
	}
	static void store6(char * base, const int * off, const __m128 (&in)[6]) {
		__m128 a0 = in[0], a1 = in[1], a2 = in[2], a3 = in[3];
		_MM_TRANSPOSE4_PS(a0, a1, a2, a3);
		const __m128d b01 = _mm_castps_pd(_mm_unpacklo_ps(in[4], in[5])); // y0 z0 y1 z1
		const __m128d b23 = _mm_castps_pd(_mm_unpackhi_ps(in[4], in[5])); // y2 z2 y3 z3
		_mm_storeu_ps(reinterpret_cast<float *>(base + off[0]), a0);
		_mm_store_sd(reinterpret_cast<double *>(base + off[0] + 16), b01);
		_mm_storeu_ps(reinterpret_cast<float *>(base + off[1]), a1);
		_mm_storeh_pd(reinterpret_cast<double *>(base + off[1] + 16), b01);
		_mm_storeu_ps(reinterpret_cast<float *>(base + off[2]), a2);
		_mm_store_sd(reinterpret_cast<double *>(base + off[2] + 16), b23);
		_mm_storeu_ps(reinterpret_cast<float *>(base + off[3]), a3);
		_mm_storeh_pd(reinterpret_cast<double *>(base + off[3] + 16), b23);
	}
};
#endif

// The operations the rotating-contact kernel adds to the float lanes, in terms of the
// ones each width defines. Spin and velocity are both float here, so the mixed products
// that one<T, Q> rounds between types are plain products.
#define HOP_WIDE_FLOAT_LANE_OPS                                                                   \
	/* spin × lever arm, as a velocity; response × impulse, as a spin */                         \
	static vec mul_spin(svec w, vec r) { return mul(w, r); }                                     \
	static svec spin(vec i, vec e) { return mul(i, e); }                                         \
	/* x / k, with m = 1/k (see one::inv_mass) */                                                \
	static vec mass(vec x, vec m) { return mul(x, m); }                                          \
	static vec hypot(vec x, vec y) { return sqrt(add(mul(x, x), mul(y, y))); }                   \
	/* m ? num / den : 1 */                                                                      \
	static vec ratio_or_one(mask m, vec num, vec den) { return select(m, div(num, den), unit()); }

#if HOP_WIDE_LANES == 8
struct lanes {
	static constexpr int width = 8;
	using vec = __m256;
	using svec = __m256;
	using mask = __m256;
	static vec load(const float * p) { return _mm256_loadu_ps(p); }
	static void store(float * p, vec v) { _mm256_storeu_ps(p, v); }
	static vec zero() { return _mm256_setzero_ps(); }
	static vec unit() { return _mm256_set1_ps(1.0f); }
	static vec add(vec a, vec b) { return _mm256_add_ps(a, b); }
	static vec sub(vec a, vec b) { return _mm256_sub_ps(a, b); }
	static vec mul(vec a, vec b) { return _mm256_mul_ps(a, b); }
	static vec div(vec a, vec b) { return _mm256_div_ps(a, b); }
	static vec sqrt(vec a) { return _mm256_sqrt_ps(a); }
	static vec neg(vec a) { return _mm256_xor_ps(a, _mm256_set1_ps(-0.0f)); }
	// Masks are all-ones lanes. Ordered compares are false on NaN, as the scalar
	// operators are; != is true on NaN, as the scalar operator is.
	static vec lt(vec a, vec b) { return _mm256_cmp_ps(a, b, _CMP_LT_OQ); }
	static vec le(vec a, vec b) { return _mm256_cmp_ps(a, b, _CMP_LE_OQ); }
	static vec gt(vec a, vec b) { return _mm256_cmp_ps(a, b, _CMP_GT_OQ); }
	static vec ne(vec a, vec b) { return _mm256_cmp_ps(a, b, _CMP_NEQ_UQ); }
	static vec and_(vec a, vec b) { return _mm256_and_ps(a, b); }
	static vec or_(vec a, vec b) { return _mm256_or_ps(a, b); }
	static vec select(vec m, vec if_set, vec if_clear) { return _mm256_blendv_ps(if_clear, if_set, m); }
	// a > 0 ? a : 0, lane by lane (NaN gives 0).
	static vec max0(vec a) { return _mm256_max_ps(a, _mm256_setzero_ps()); }
	// Lane i reads the float at base + byte_offset[i].
	static vec gather(const char * base, const int * byte_offset) {
		const __m256i off = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(byte_offset));
		return _mm256_i32gather_ps(reinterpret_cast<const float *>(base), off, 1);
	}
	// Six floats per lane, from or to base + byte_offset[i]: lane i of out[k] is float k
	// there. Four lanes at a time, as the 4-wide lanes do it.
	static void load6(const char * base, const int * byte_offset, vec (&out)[6]) {
		__m128 lo[6], hi[6];
		quad::load6(base, byte_offset, lo);
		quad::load6(base, byte_offset + 4, hi);
		for (int k = 0; k < 6; ++k)
			out[k] = _mm256_insertf128_ps(_mm256_castps128_ps256(lo[k]), hi[k], 1);
	}
	static void store6(char * base, const int * byte_offset, const vec (&in)[6]) {
		__m128 lo[6], hi[6];
		for (int k = 0; k < 6; ++k) {
			lo[k] = _mm256_castps256_ps128(in[k]);
			hi[k] = _mm256_extractf128_ps(in[k], 1);
		}
		quad::store6(base, byte_offset, lo);
		quad::store6(base, byte_offset + 4, hi);
	}
	HOP_WIDE_FLOAT_LANE_OPS
};
#elif HOP_WIDE_LANES == 4
struct lanes {
	static constexpr int width = 4;
	using vec = __m128;
	using svec = __m128;
	using mask = __m128;
	static vec load(const float * p) { return _mm_loadu_ps(p); }
	static void store(float * p, vec v) { _mm_storeu_ps(p, v); }
	static vec zero() { return _mm_setzero_ps(); }
	static vec unit() { return _mm_set1_ps(1.0f); }
	static vec add(vec a, vec b) { return _mm_add_ps(a, b); }
	static vec sub(vec a, vec b) { return _mm_sub_ps(a, b); }
	static vec mul(vec a, vec b) { return _mm_mul_ps(a, b); }
	static vec div(vec a, vec b) { return _mm_div_ps(a, b); }
	static vec sqrt(vec a) { return _mm_sqrt_ps(a); }
	static vec neg(vec a) { return _mm_xor_ps(a, _mm_set1_ps(-0.0f)); }
	static vec lt(vec a, vec b) { return _mm_cmplt_ps(a, b); }
	static vec le(vec a, vec b) { return _mm_cmple_ps(a, b); }
	static vec gt(vec a, vec b) { return _mm_cmpgt_ps(a, b); }
	static vec ne(vec a, vec b) { return _mm_cmpneq_ps(a, b); }
	static vec and_(vec a, vec b) { return _mm_and_ps(a, b); }
	static vec or_(vec a, vec b) { return _mm_or_ps(a, b); }
	static vec select(vec m, vec if_set, vec if_clear) { return _mm_or_ps(_mm_and_ps(m, if_set), _mm_andnot_ps(m, if_clear)); }
	static vec max0(vec a) { return _mm_max_ps(a, _mm_setzero_ps()); }
	static vec gather(const char * base, const int * byte_offset) {
		float f[4];
		for (int i = 0; i < 4; ++i)
			f[i] = *reinterpret_cast<const float *>(base + byte_offset[i]);
		return _mm_loadu_ps(f);
	}
	static void load6(const char * base, const int * byte_offset, vec (&out)[6]) { quad::load6(base, byte_offset, out); }
	static void store6(char * base, const int * byte_offset, const vec (&in)[6]) { quad::store6(base, byte_offset, in); }
	HOP_WIDE_FLOAT_LANE_OPS
};
#endif
#undef HOP_WIDE_FLOAT_LANE_OPS

// One lane in any scalar type: the operations of lanes above, on T (positions,
// velocities, impulses) and Q (spin). Masks are bools. For float it is operation for
// operation what a SIMD lane does, max0 and select included; for the other types it is
// the arithmetic the scalar solver already uses (mixed products rounded once, fixed16's
// careful length, division by the effective mass rather than by a reciprocal).
template <typename T, typename Q = T> struct one {
	static constexpr int width = 1;
	using vec = T;
	using svec = Q;
	using mask = bool;
	static constexpr bool floating = std::is_floating_point_v<T>;
	static vec load(const T * p) { return *p; }
	static void store(T * p, vec v) { *p = v; }
	static vec zero() { return T {}; }
	static vec unit() { return scalar_traits<T>::one(); }
	template <typename X> static X add(X a, X b) { return a + b; }
	template <typename X> static X sub(X a, X b) { return a - b; }
	static vec mul(vec a, vec b) { return a * b; }
	static vec div(vec a, vec b) { return a / b; }
	static mask gt(vec a, vec b) { return a > b; }
	static mask and_(mask a, mask b) { return a && b; }
	static vec select(mask m, vec if_set, vec if_clear) { return m ? if_set : if_clear; }
	static vec max0(vec a) { return a > T {} ? a : T {}; }
	// m ? num / den : 1, dividing only when m (so fixed point never divides by zero).
	static vec ratio_or_one(mask m, vec num, vec den) { return m ? num / den : unit(); }
	static vec mul_spin(svec w, vec r) { return mul_as<T>(w, r); }
	static svec spin(vec i, vec e) { return mul_as<Q>(i, e); }
	// Floating types keep the reciprocal of the effective mass and multiply, as the SIMD
	// lanes do; fixed point keeps the mass itself and divides, which holds its precision.
	static vec mass(vec x, vec m) {
		if constexpr (floating)
			return x * m;
		else
			return x / m;
	}
	static T inv_mass(T k) {
		if constexpr (floating)
			return T(1) / k;
		else
			return k;
	}
	static vec hypot(vec x, vec y) {
		if constexpr (floating)
			return scalar_traits<T>::sqrt(x * x + y * y);
		else
			return length(vec3<T>(x, y, T {}));
	}
};

} // namespace wide
} // namespace hop
