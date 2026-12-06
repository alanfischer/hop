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

#if HOP_WIDE_LANES == 8
struct lanes {
	static constexpr int width = 8;
	using vec = __m256;
	static vec load(const float * p) { return _mm256_loadu_ps(p); }
	static void store(float * p, vec v) { _mm256_storeu_ps(p, v); }
	static vec zero() { return _mm256_setzero_ps(); }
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
	// Lane i reads the float at base + byte_offset[i].
	static vec gather(const char * base, const int * byte_offset) {
		const __m256i off = _mm256_loadu_si256(reinterpret_cast<const __m256i *>(byte_offset));
		return _mm256_i32gather_ps(reinterpret_cast<const float *>(base), off, 1);
	}
};
#elif HOP_WIDE_LANES == 4
struct lanes {
	static constexpr int width = 4;
	using vec = __m128;
	static vec load(const float * p) { return _mm_loadu_ps(p); }
	static void store(float * p, vec v) { _mm_storeu_ps(p, v); }
	static vec zero() { return _mm_setzero_ps(); }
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
	static vec gather(const char * base, const int * byte_offset) {
		float f[4];
		for (int i = 0; i < 4; ++i)
			f[i] = *reinterpret_cast<const float *>(base + byte_offset[i]);
		return _mm_loadu_ps(f);
	}
};
#endif

} // namespace wide
} // namespace hop
