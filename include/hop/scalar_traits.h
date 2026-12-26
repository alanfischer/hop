#pragma once

#include <cmath>
#include <type_traits>
#include <hop/fixed8.h>
#include <hop/fixed12.h>
#include <hop/fixed16.h>
#include <hop/fixed32.h>

namespace hop {

template <typename T> struct is_fixed_scalar : std::false_type {};
template <> struct is_fixed_scalar<fixed8> : std::true_type {};
template <> struct is_fixed_scalar<fixed12> : std::true_type {};
template <> struct is_fixed_scalar<fixed16> : std::true_type {};
template <> struct is_fixed_scalar<fixed32> : std::true_type {};
template <typename T> inline constexpr bool is_fixed_scalar_v = is_fixed_scalar<T>::value;

// scalar_traits<float>
template <typename T> struct scalar_traits;

template <> struct scalar_traits<float> {
	using type = float;

	static constexpr float one() { return 1.0f; }
	static constexpr float zero() { return 0.0f; }
	static constexpr float half() { return 0.5f; }
	static constexpr float two() { return 2.0f; }
	static constexpr float three() { return 3.0f; }
	static constexpr float four() { return 4.0f; }
	static constexpr float quarter() { return 0.25f; }
	static constexpr float third() { return 1.0f / 3.0f; }
	static constexpr float two_thirds() { return 2.0f / 3.0f; }
	static constexpr float pi() { return 3.14159265358979323846f; }
	static constexpr float two_pi() { return pi() * 2.0f; }
	static constexpr float half_pi() { return pi() / 2.0f; }

	static constexpr float from_milli(int m) { return static_cast<float>(m) / 1000.0f; }
	static constexpr float from_int(int i) { return static_cast<float>(i); }
	static constexpr int to_int(float v) { return static_cast<int>(v); }
	static constexpr float to_float(float v) { return v; }

	static float abs(float v) { return std::fabs(v); }
	static float sqrt(float v) { return std::sqrt(v); }
	static float sin(float v) { return std::sin(v); }
	static float cos(float v) { return std::cos(v); }
	static float asin(float v) { return std::asin(v); }
	static float acos(float v) { return std::acos(v); }
	static float atan2(float y, float x) { return std::atan2(y, x); }

	static bool is_real(float v) { return !std::isnan(v) && !std::isinf(v); }

	static float min_val(float a, float b) { return a < b ? a : b; }
	static float max_val(float a, float b) { return a > b ? a : b; }
	static float clamp(float low, float high, float v) { return min_val(high, max_val(low, v)); }

	static float mul(float a, float b) { return a * b; }
	static float div(float a, float b) { return a / b; }
	static float madd(float a, float b, float c) { return a * b + c; }
	static float square(float v) { return v * v; }

	// Epsilon
	static float make_epsilon(float epsilon) { return epsilon; }

	// A representable squared-magnitude threshold for "this vector is ~zero" tests.
	// For float this is just epsilon²; the fixed-point specializations floor it at
	// the smallest representable value, because epsilon² underflows to 0 there
	// (e.g. epsilon=0.001 in Q16.16) and would silently disable the guard.
	static float epsilon_squared(float epsilon) { return epsilon * epsilon; }

	static float default_epsilon() { return 0.001f; }
	static float default_max_position_component() { return 100000.0f; }
	// Largest trace displacement component the narrowphase carries. Its quadratics square
	// displacement x distance, which overflows near 1e19; this leaves room for a target
	// ~1e7 away. Clip longer ("infinite") rays to the world bounds before tracing.
	static constexpr float max_trace_component() { return 1e12f; }
	static float default_max_velocity_component() { return 1000.0f; }
	static float default_max_angular_velocity_component() { return 50.0f; } // rad/s (~8 rev/s)
	static float default_max_force_component() { return 1000.0f; }
	static float default_deactivate_speed(float epsilon) { return epsilon * 2.0f; }

	// Cap — clamp + NaN guard
	static float cap(float v, float limit) {
		v = max_val(-limit, v);
		v = min_val(limit, v);
		return is_real(v) ? v : 0.0f;
	}
};

// scalar_traits<double>
template <> struct scalar_traits<double> {
	using type = double;

	static constexpr double one() { return 1.0; }
	static constexpr double zero() { return 0.0; }
	static constexpr double half() { return 0.5; }
	static constexpr double two() { return 2.0; }
	static constexpr double three() { return 3.0; }
	static constexpr double four() { return 4.0; }
	static constexpr double quarter() { return 0.25; }
	static constexpr double third() { return 1.0 / 3.0; }
	static constexpr double two_thirds() { return 2.0 / 3.0; }
	static constexpr double pi() { return 3.14159265358979323846; }
	static constexpr double two_pi() { return pi() * 2.0; }
	static constexpr double half_pi() { return pi() / 2.0; }

	static constexpr double from_milli(int m) { return static_cast<double>(m) / 1000.0; }
	static constexpr double from_int(int i) { return static_cast<double>(i); }
	static constexpr int to_int(double v) { return static_cast<int>(v); }
	static constexpr float to_float(double v) { return static_cast<float>(v); }

	static double abs(double v) { return std::fabs(v); }
	static double sqrt(double v) { return std::sqrt(v); }
	static double sin(double v) { return std::sin(v); }
	static double cos(double v) { return std::cos(v); }
	static double asin(double v) { return std::asin(v); }
	static double acos(double v) { return std::acos(v); }
	static double atan2(double y, double x) { return std::atan2(y, x); }

	static bool is_real(double v) { return !std::isnan(v) && !std::isinf(v); }

	static double min_val(double a, double b) { return a < b ? a : b; }
	static double max_val(double a, double b) { return a > b ? a : b; }
	static double clamp(double low, double high, double v) { return min_val(high, max_val(low, v)); }

	static double mul(double a, double b) { return a * b; }
	static double div(double a, double b) { return a / b; }
	static double madd(double a, double b, double c) { return a * b + c; }
	static double square(double v) { return v * v; }

	// Epsilon
	static double make_epsilon(double epsilon) { return epsilon; }
	static double epsilon_squared(double epsilon) { return epsilon * epsilon; }

	static double default_epsilon() { return 0.001; }
	static double default_max_position_component() { return 100000.0; }
	static constexpr double max_trace_component() { return 1e100; }
	static double default_max_velocity_component() { return 1000.0; }
	static double default_max_angular_velocity_component() { return 50.0; } // rad/s (~8 rev/s)
	static double default_max_force_component() { return 1000.0; }
	static double default_deactivate_speed(double epsilon) { return epsilon * 2.0; }

	// Cap — clamp + NaN guard
	static double cap(double v, double limit) {
		v = max_val(-limit, v);
		v = min_val(limit, v);
		return is_real(v) ? v : 0.0;
	}
};

// scalar_traits<fixed16>
template <> struct scalar_traits<fixed16> {
	using type = fixed16;

	static constexpr fixed16 one() { return fixed16::from_raw(65536); }
	static constexpr fixed16 zero() { return fixed16::from_raw(0); }
	static constexpr fixed16 half() { return fixed16::from_raw(32768); }
	static constexpr fixed16 two() { return fixed16::from_raw(131072); }
	static constexpr fixed16 three() { return fixed16::from_raw(196608); }
	static constexpr fixed16 four() { return fixed16::from_raw(262144); }
	static constexpr fixed16 quarter() { return fixed16::from_raw(16384); }
	static constexpr fixed16 third() { return fixed16::from_raw(21845); }
	static constexpr fixed16 two_thirds() { return fixed16::from_raw(43690); }
	static constexpr fixed16 pi() { return fixed16::from_raw(205887); }
	static constexpr fixed16 two_pi() { return fixed16::from_raw(411774); }
	static constexpr fixed16 half_pi() { return fixed16::from_raw(102943); }

	static constexpr fixed16 from_milli(int m) { return fixed16::from_milli(m); }
	static constexpr fixed16 from_int(int i) { return fixed16::from_int(i); }
	static constexpr int to_int(fixed16 v) { return v.to_int(); }
	static constexpr float to_float(fixed16 v) { return v.to_float(); }

	// Bit-hack abs
	static constexpr fixed16 abs(fixed16 v) { return fixed16::from_raw((v.raw ^ (v.raw >> 31)) - (v.raw >> 31)); }

	// Newton-Raphson sqrt with bit-scan initial guess.
	//
	// For Q16.16 raw r (representing r / 65536), sqrt value = sqrt(r) / 256,
	// and the raw of that is sqrt(r) * 256. When r ≈ 2^n (n = highest set bit),
	// sqrt(r) ≈ 2^(n/2), so sqrt_raw ≈ 2^(n/2 + 8). That initial guess is
	// within a factor of √2 of the true answer, and the result is the exact
	// floor(sqrt(raw · 2^16)), as fixed8's and fixed12's are. From the guess, integer
	// Newton steps stay at or above the root, so after 4 of them (3 stopped up to 2e-4 of
	// the root over it) the result is the root or one more, which one multiply settles.
	// An exhaustive check of every raw found that. A digit-by-digit root, as fixed12's,
	// is exact too but ten times slower on a PC.
	//
	// A platform can supply its own through HOP_FIXED16_SQRT_RAW (raw in, raw root out,
	// 0 for raw ≤ 0), as for fixed8's and fixed12's. It must be this exact root, so that
	// results stay the same with and without it.
	static fixed16 sqrt(fixed16 v) {
#if defined(HOP_FIXED16_SQRT_RAW)
		return fixed16::from_raw(HOP_FIXED16_SQRT_RAW(v.raw));
#endif
		if (v.raw <= 0)
			return zero();
		int32_t r = v.raw;
		int n = 0;
		if (r & 0xFFFF0000) { n |= 16; r >>= 16; }
		if (r & 0x0000FF00) { n |=  8; r >>=  8; }
		if (r & 0x000000F0) { n |=  4; r >>=  4; }
		if (r & 0x0000000C) { n |=  2; r >>=  2; }
		if (r & 0x00000002) { n |=  1; }
		const int e = (n >> 1) + 8;
		int32_t s = int32_t(1) << e;
		// The first step divides by the guess, a power of two: v.raw·2^16 / 2^e is a shift,
		// exactly (both positive, and the quotient is under 2^26). The others go through
		// fixed16's divide (and so its HOP_FIXED16_DIV_RAW): truncating is flooring here,
		// as the >> 16 of a 2^32-scaled quotient was.
		s = (s + (e <= 16 ? v.raw << (16 - e) : v.raw >> (e - 16))) >> 1;
		for (int i = 0; i < 3; ++i)
			s = (s + fixed16::div_raw(v.raw, s)) >> 1;
		if (int64_t(s) * s > (int64_t(v.raw) << 16))
			--s;
		return fixed16::from_raw(s);
	}

	// Polynomial sin (from toadlet mathfixed)
	static constexpr fixed16 sin(fixed16 f) {
		constexpr int32_t two_pi_raw = 411774;
		constexpr int32_t pi_raw = 205887;
		constexpr int32_t half_pi_raw = 102943;
		constexpr int32_t one_raw = 65536;

		if (f.raw < 0)
			f.raw = ((f.raw % two_pi_raw) + two_pi_raw);
		else if (f.raw >= two_pi_raw)
			f.raw = f.raw % two_pi_raw;

		int sign = 1;
		if (f.raw > half_pi_raw && f.raw <= pi_raw) {
			f.raw = pi_raw - f.raw;
		} else if (f.raw > pi_raw && f.raw <= pi_raw + half_pi_raw) {
			f.raw = f.raw - pi_raw;
			sign = -1;
		} else if (f.raw > pi_raw + half_pi_raw) {
			f.raw = two_pi_raw - f.raw;
			sign = -1;
		}

		int32_t sqr = static_cast<int32_t>((static_cast<int64_t>(f.raw) * f.raw) >> 16);
		int32_t result = 498;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * sqr) >> 16);
		result -= 10882;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * sqr) >> 16);
		result += one_raw;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		return fixed16::from_raw(sign * result);
	}

	// Polynomial cos (from toadlet mathfixed)
	static fixed16 cos(fixed16 f) {
		constexpr int32_t two_pi_raw = 411774;
		constexpr int32_t pi_raw = 205887;
		constexpr int32_t half_pi_raw = 102943;
		constexpr int32_t one_raw = 65536;

		if (f.raw < 0)
			f.raw = ((f.raw % two_pi_raw) + two_pi_raw);
		else if (f.raw >= two_pi_raw)
			f.raw = f.raw % two_pi_raw;

		int sign = 1;
		if (f.raw > half_pi_raw && f.raw <= pi_raw) {
			f.raw = pi_raw - f.raw;
			sign = -1;
		} else if (f.raw > pi_raw && f.raw <= pi_raw + half_pi_raw) {
			f.raw = f.raw - pi_raw;
			sign = -1;
		} else if (f.raw > pi_raw + half_pi_raw) {
			f.raw = two_pi_raw - f.raw;
		}

		int32_t sqr = static_cast<int32_t>((static_cast<int64_t>(f.raw) * f.raw) >> 16);
		int32_t result = 2328;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * sqr) >> 16);
		result -= 32551;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * sqr) >> 16);
		result += one_raw;
		return fixed16::from_raw(result * sign);
	}

	// Polynomial asin (from toadlet mathfixed)
	static fixed16 asin(fixed16 f) {
		constexpr int32_t one_raw = 65536;
		constexpr int32_t half_pi_raw = 102943;
		int32_t f_root = sqrt(fixed16::from_raw(one_raw - f.raw)).raw;
		int32_t result = -1228;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result += 4866;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result -= 13901;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result += 102939;
		result = half_pi_raw - static_cast<int32_t>((static_cast<int64_t>(f_root) * result) >> 16);
		return fixed16::from_raw(result);
	}

	// Polynomial acos (from toadlet mathfixed)
	static fixed16 acos(fixed16 f) {
		constexpr int32_t one_raw = 65536;
		int32_t f_root = sqrt(fixed16::from_raw(one_raw - f.raw)).raw;
		int32_t result = -1228;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result += 4866;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result -= 13901;
		result = static_cast<int32_t>((static_cast<int64_t>(result) * f.raw) >> 16);
		result += 102939;
		result = static_cast<int32_t>((static_cast<int64_t>(f_root) * result) >> 16);
		return fixed16::from_raw(result);
	}

	// Polynomial atan2 (from toadlet mathfixed)
	static fixed16 atan2(fixed16 y, fixed16 x) {
		constexpr int32_t quarter_pi_raw = 51471;
		constexpr int32_t three_quarter_pi_raw = 154414;

		int32_t absy = ((y.raw ^ (y.raw >> 31)) - (y.raw >> 31)) + 1;
		int32_t angle;
		// The ratio is a fixed16 divide; use operator/ (UB-safe) rather than inlining
		// `(num << 32) / den >> 16`, whose left-shift is UB when num is negative.
		if (x.raw >= 0) {
			int32_t r = (fixed16::from_raw(x.raw - absy) / fixed16::from_raw(x.raw + absy)).raw;
			angle = quarter_pi_raw - static_cast<int32_t>((static_cast<int64_t>(quarter_pi_raw) * r) >> 16);
		} else {
			int32_t r = (fixed16::from_raw(x.raw + absy) / fixed16::from_raw(y.raw - absy)).raw;
			angle = three_quarter_pi_raw - static_cast<int32_t>((static_cast<int64_t>(quarter_pi_raw) * r) >> 16);
		}
		return fixed16::from_raw(y.raw < 0 ? -angle : angle);
	}

	static constexpr bool is_real(fixed16) { return true; }

	// Ternary, not the branchless `b + ((a-b) & -(a<b))` bit-hack: `a.raw - b.raw`
	// overflows int32 for far-apart operands (UB). The compiler still emits a cmov.
	static constexpr fixed16 min_val(fixed16 a, fixed16 b) { return a.raw < b.raw ? a : b; }
	static constexpr fixed16 max_val(fixed16 a, fixed16 b) { return a.raw < b.raw ? b : a; }

	static constexpr fixed16 clamp(fixed16 low, fixed16 high, fixed16 v) { return min_val(high, max_val(low, v)); }

	static constexpr fixed16 mul(fixed16 a, fixed16 b) { return a * b; }
	static constexpr fixed16 div(fixed16 a, fixed16 b) { return a / b; }
	static constexpr fixed16 madd(fixed16 a, fixed16 b, fixed16 c) { return a * b + c; }
	static constexpr fixed16 square(fixed16 v) { return v * v; }

	// Epsilon (fixed uses bit-shift)
	static fixed16 make_epsilon(int epsilon_bits) { return fixed16::from_raw(int32_t(1) << epsilon_bits); }

	// epsilon² underflows to 0 in Q16.16 (e.g. epsilon=0.001 → raw 65, 65²>>16 = 0),
	// which would disable every "vector ~zero" guard that compares against it. Floor
	// at the smallest representable positive so the guard can still fire.
	static fixed16 epsilon_squared(fixed16 epsilon) { return max_val(epsilon * epsilon, fixed16::from_raw(1)); }

	static int default_epsilon_bits() { return 4; }
	// Parity with the float traits so generic callers can ask for an epsilon without
	// branching on is_fixed_scalar (e.g. get_axis_angle_from_quat's tolerance).
	static fixed16 default_epsilon() { return make_epsilon(default_epsilon_bits()); }
	static fixed16 default_max_position_component() { return fixed16::from_raw(0x7FFF0000); } // ~32767
	static fixed16 default_max_velocity_component() { return fixed16::from_int(104); }
	static fixed16 default_max_angular_velocity_component() { return fixed16::from_int(50); } // rad/s (~8 rev/s)
	static fixed16 default_max_force_component() { return fixed16::from_int(104); }
	static fixed16 default_deactivate_speed(fixed16) { return fixed16::from_raw(int32_t(1) << 8); }

	// Cap — branchless clamp (no NaN possible for fixed)
	static constexpr fixed16 cap(fixed16 v, fixed16 limit) {
		return min_val(limit, max_val(fixed16::from_raw(-limit.raw), v));
	}
};

// scalar_traits<fixed32>
template <> struct scalar_traits<fixed32> {
	using type = fixed32;

	static constexpr fixed32 one() { return fixed32::from_raw(4294967296LL); }
	static constexpr fixed32 zero() { return fixed32::from_raw(0); }
	static constexpr fixed32 half() { return fixed32::from_raw(2147483648LL); }
	static constexpr fixed32 two() { return fixed32::from_raw(8589934592LL); }
	static constexpr fixed32 three() { return fixed32::from_raw(12884901888LL); }
	static constexpr fixed32 four() { return fixed32::from_raw(17179869184LL); }
	static constexpr fixed32 quarter() { return fixed32::from_raw(1073741824LL); }
	static constexpr fixed32 third() { return fixed32::from_raw(1431655765LL); }
	static constexpr fixed32 two_thirds() { return fixed32::from_raw(2863311530LL); }
	static constexpr fixed32 pi() { return fixed32::from_raw(13493037705LL); }
	static constexpr fixed32 two_pi() { return fixed32::from_raw(26986075410LL); }
	static constexpr fixed32 half_pi() { return fixed32::from_raw(6746518852LL); }

	static constexpr fixed32 from_milli(int m) { return fixed32::from_milli(m); }
	static constexpr fixed32 from_int(int i) { return fixed32::from_int(i); }
	static constexpr int to_int(fixed32 v) { return v.to_int(); }
	static constexpr float to_float(fixed32 v) { return v.to_float(); }

	// Bit-hack abs
	static constexpr fixed32 abs(fixed32 v) { return fixed32::from_raw((v.raw ^ (v.raw >> 63)) - (v.raw >> 63)); }

	// Newton-Raphson sqrt with bit-scan initial guess.
	//
	// For Q32.32 raw r (representing r / 2^32), sqrt value = sqrt(r) / 2^16,
	// and the raw of that is sqrt(r) * 2^16. When r ≈ 2^n (n = highest set bit),
	// sqrt(r) ≈ 2^(n/2), so sqrt_raw ≈ 2^(n/2 + 16). 4 iterations of Newton
	// converge to <1e-9 relative error from the initial within-√2 guess.
	static fixed32 sqrt(fixed32 v) {
		if (v.raw <= 0)
			return zero();
		int64_t r = v.raw;
		int n = 0;
		if (r & 0xFFFFFFFF00000000LL) { n |= 32; r >>= 32; }
		if (r & 0x00000000FFFF0000LL) { n |= 16; r >>= 16; }
		if (r & 0x000000000000FF00LL) { n |=  8; r >>=  8; }
		if (r & 0x00000000000000F0LL) { n |=  4; r >>=  4; }
		if (r & 0x000000000000000CLL) { n |=  2; r >>=  2; }
		if (r & 0x0000000000000002LL) { n |=  1; }
		const int e = (n >> 1) + 16;
		int64_t s = int64_t(1) << e;
		// As fixed16's: the first step divides by the guess, a power of two, so
		// v.raw·2^32 / 2^e is a shift, exactly (both positive, quotient under 2^50).
		// That saves a 128-bit divide, a 128-trip loop on the portable path.
		s = (s + (e <= 32 ? v.raw << (32 - e) : v.raw >> (e - 32))) >> 1;
		for (int i = 0; i < 3; ++i)
			s = (s + detail::shl32_div(v.raw, s)) >> 1;
		return fixed32::from_raw(s);
	}

	// Polynomial sin — same minimax approximation as fixed16, rescaled to Q32.32.
	static fixed32 sin(fixed32 f) {
		constexpr int64_t two_pi_raw = 26986075410LL;
		constexpr int64_t pi_raw = 13493037705LL;
		constexpr int64_t half_pi_raw = 6746518852LL;
		constexpr int64_t one_raw = 4294967296LL;

		if (f.raw < 0)
			f.raw = ((f.raw % two_pi_raw) + two_pi_raw);
		else if (f.raw >= two_pi_raw)
			f.raw = f.raw % two_pi_raw;

		int sign = 1;
		if (f.raw > half_pi_raw && f.raw <= pi_raw) {
			f.raw = pi_raw - f.raw;
		} else if (f.raw > pi_raw && f.raw <= pi_raw + half_pi_raw) {
			f.raw = f.raw - pi_raw;
			sign = -1;
		} else if (f.raw > pi_raw + half_pi_raw) {
			f.raw = two_pi_raw - f.raw;
			sign = -1;
		}

		int64_t sqr = detail::mul_shr32(f.raw, f.raw);
		int64_t result = 498LL << 16;
		result = detail::mul_shr32(result, sqr);
		result -= 10882LL << 16;
		result = detail::mul_shr32(result, sqr);
		result += one_raw;
		result = detail::mul_shr32(result, f.raw);
		return fixed32::from_raw(sign * result);
	}

	// Polynomial cos — same minimax approximation as fixed16, rescaled to Q32.32.
	static fixed32 cos(fixed32 f) {
		constexpr int64_t two_pi_raw = 26986075410LL;
		constexpr int64_t pi_raw = 13493037705LL;
		constexpr int64_t half_pi_raw = 6746518852LL;
		constexpr int64_t one_raw = 4294967296LL;

		if (f.raw < 0)
			f.raw = ((f.raw % two_pi_raw) + two_pi_raw);
		else if (f.raw >= two_pi_raw)
			f.raw = f.raw % two_pi_raw;

		int sign = 1;
		if (f.raw > half_pi_raw && f.raw <= pi_raw) {
			f.raw = pi_raw - f.raw;
			sign = -1;
		} else if (f.raw > pi_raw && f.raw <= pi_raw + half_pi_raw) {
			f.raw = f.raw - pi_raw;
			sign = -1;
		} else if (f.raw > pi_raw + half_pi_raw) {
			f.raw = two_pi_raw - f.raw;
		}

		int64_t sqr = detail::mul_shr32(f.raw, f.raw);
		int64_t result = 2328LL << 16;
		result = detail::mul_shr32(result, sqr);
		result -= 32551LL << 16;
		result = detail::mul_shr32(result, sqr);
		result += one_raw;
		return fixed32::from_raw(result * sign);
	}

	// Polynomial asin — same approximation as fixed16, rescaled to Q32.32.
	static fixed32 asin(fixed32 f) {
		constexpr int64_t one_raw = 4294967296LL;
		constexpr int64_t half_pi_raw = 6746518852LL;
		int64_t f_root = sqrt(fixed32::from_raw(one_raw - f.raw)).raw;
		int64_t result = -(1228LL << 16);
		result = detail::mul_shr32(result, f.raw);
		result += 4866LL << 16;
		result = detail::mul_shr32(result, f.raw);
		result -= 13901LL << 16;
		result = detail::mul_shr32(result, f.raw);
		result += 102939LL << 16;
		result = half_pi_raw - detail::mul_shr32(f_root, result);
		return fixed32::from_raw(result);
	}

	// Polynomial acos — same approximation as fixed16, rescaled to Q32.32.
	static fixed32 acos(fixed32 f) {
		constexpr int64_t one_raw = 4294967296LL;
		int64_t f_root = sqrt(fixed32::from_raw(one_raw - f.raw)).raw;
		int64_t result = -(1228LL << 16);
		result = detail::mul_shr32(result, f.raw);
		result += 4866LL << 16;
		result = detail::mul_shr32(result, f.raw);
		result -= 13901LL << 16;
		result = detail::mul_shr32(result, f.raw);
		result += 102939LL << 16;
		result = detail::mul_shr32(f_root, result);
		return fixed32::from_raw(result);
	}

	// Polynomial atan2 — same approximation as fixed16, rescaled to Q32.32.
	static fixed32 atan2(fixed32 y, fixed32 x) {
		constexpr int64_t quarter_pi_raw = 3373259426LL;
		constexpr int64_t three_quarter_pi_raw = 10119778279LL;

		int64_t absy = ((y.raw ^ (y.raw >> 63)) - (y.raw >> 63)) + 1;
		int64_t angle;
		if (x.raw >= 0) {
			int64_t r = detail::shl32_div(x.raw - absy, x.raw + absy);
			angle = quarter_pi_raw - detail::mul_shr32(quarter_pi_raw, r);
		} else {
			int64_t r = detail::shl32_div(x.raw + absy, y.raw - absy);
			angle = three_quarter_pi_raw - detail::mul_shr32(quarter_pi_raw, r);
		}
		return fixed32::from_raw(y.raw < 0 ? -angle : angle);
	}

	static constexpr bool is_real(fixed32) { return true; }

	// Ternary, not the branchless `b + ((a-b) & -(a<b))` bit-hack: `a.raw - b.raw`
	// overflows int64 for far-apart operands (UB). The compiler still emits a cmov.
	static constexpr fixed32 min_val(fixed32 a, fixed32 b) { return a.raw < b.raw ? a : b; }
	static constexpr fixed32 max_val(fixed32 a, fixed32 b) { return a.raw < b.raw ? b : a; }

	static constexpr fixed32 clamp(fixed32 low, fixed32 high, fixed32 v) { return min_val(high, max_val(low, v)); }

	static constexpr fixed32 mul(fixed32 a, fixed32 b) { return a * b; }
	static constexpr fixed32 div(fixed32 a, fixed32 b) { return a / b; }
	static constexpr fixed32 madd(fixed32 a, fixed32 b, fixed32 c) { return a * b + c; }
	static constexpr fixed32 square(fixed32 v) { return v * v; }

	// Epsilon (fixed uses bit-shift; default gives same float epsilon as fixed16's default of 4 bits)
	static fixed32 make_epsilon(int epsilon_bits) { return fixed32::from_raw(1LL << epsilon_bits); }

	// Q32.32 has the range to hold the default epsilon² (unlike fixed16), but floor
	// it anyway so a caller passing a tiny epsilon can't drive the guard to 0.
	static fixed32 epsilon_squared(fixed32 epsilon) { return max_val(epsilon * epsilon, fixed32::from_raw(1)); }

	static int default_epsilon_bits() { return 20; }
	static fixed32 default_epsilon() { return make_epsilon(default_epsilon_bits()); }
	static fixed32 default_max_position_component() { return fixed32::from_raw(int64_t(100000) << 32); } // not from_int: int may be 16 bits
	static fixed32 default_max_velocity_component() { return fixed32::from_int(1000); }
	static fixed32 default_max_angular_velocity_component() { return fixed32::from_int(50); } // rad/s (~8 rev/s)
	static fixed32 default_max_force_component() { return fixed32::from_int(1000); }
	// 2^-8 ≈ 0.0039, matching fixed16's default_deactivate_speed of from_raw(1 << 8) / 2^16
	static fixed32 default_deactivate_speed(fixed32) { return fixed32::from_raw(1LL << 24); }

	// Cap — branchless clamp (no NaN possible for fixed)
	static constexpr fixed32 cap(fixed32 v, fixed32 limit) {
		return min_val(limit, max_val(fixed32::from_raw(-limit.raw), v));
	}
};

// scalar_traits<fixed12>
template <> struct scalar_traits<fixed12> {
	using type = fixed12;

	static constexpr fixed12 one() { return fixed12::from_raw(4096); }
	static constexpr fixed12 zero() { return fixed12::from_raw(0); }
	static constexpr fixed12 half() { return fixed12::from_raw(2048); }
	static constexpr fixed12 two() { return fixed12::from_raw(8192); }
	static constexpr fixed12 three() { return fixed12::from_raw(12288); }
	static constexpr fixed12 four() { return fixed12::from_raw(16384); }
	static constexpr fixed12 quarter() { return fixed12::from_raw(1024); }
	static constexpr fixed12 third() { return fixed12::from_raw(1365); }
	static constexpr fixed12 two_thirds() { return fixed12::from_raw(2731); }
	static constexpr fixed12 pi() { return fixed12::from_raw(12868); }
	static constexpr fixed12 two_pi() { return fixed12::from_raw(25736); }
	static constexpr fixed12 half_pi() { return fixed12::from_raw(6434); }

	static constexpr fixed12 from_milli(int m) { return fixed12::from_milli(m); }
	static constexpr fixed12 from_int(int i) { return fixed12::from_int(i); }
	static constexpr int to_int(fixed12 v) { return v.to_int(); }
	static constexpr float to_float(fixed12 v) { return v.to_float(); }

	static constexpr fixed12 abs(fixed12 v) { return v.raw < 0 ? -v : v; }

	// Exact floor(sqrt(raw · 2^12)), digit by digit: no multiply or divide, which is
	// what an 8-bit CPU wants, and no 64-bit math either. The radicand raw·2^12 is 35
	// bits, but its low 12 are zero, so it is fed in two bits at a time from raw and
	// then six pairs of zeros; the root stays under 2^18 and the remainder under
	// 2^19, so everything fits a uint32_t.
	//
	// A platform can supply its own through HOP_FIXED12_SQRT_RAW (raw in, raw root
	// out, 0 for raw ≤ 0), as for fixed12's multiply and divide.
	static fixed12 sqrt(fixed12 v) {
#if defined(HOP_FIXED12_SQRT_RAW)
		return fixed12::from_raw(HOP_FIXED12_SQRT_RAW(v.raw));
#endif
		if (v.raw <= 0)
			return zero();
		// raw's 23 bits at the top of n, so its next pair is always n >> 30: constant
		// shifts only (a variable one is a library call on the 6502).
		uint32_t n = static_cast<uint32_t>(v.raw) << 8;
		uint32_t root = 0, rem = 0;
		for (int pair = 0; pair < 18; ++pair) { // 12 pairs from raw, then 6 of zeros
			rem = (rem << 2) | (n >> 30);
			n <<= 2;
			root <<= 1;
			const uint32_t trial = (root << 1) | 1u;
			if (rem >= trial) {
				rem -= trial;
				root |= 1u;
			}
		}
		return fixed12::from_raw(static_cast<int32_t>(root));
	}

	// Trig through fixed16's polynomials: Q12.12 → Q16.16 is a 4-bit shift each way.
	static fixed16 widen(fixed12 v) { return fixed16::from_raw(static_cast<int32_t>(static_cast<uint32_t>(v.raw) << 4)); }
	static fixed12 narrow(fixed16 v) { return fixed12::from_raw((v.raw + 8) >> 4); }
	static fixed12 sin(fixed12 f) { return narrow(scalar_traits<fixed16>::sin(widen(f))); }
	// cos(x) = sin(x + π/2): fixed16's sine polynomial is good to ~3e-4, its cosine
	// only to ~9e-3 near ±π/2.
	static fixed12 cos(fixed12 f) { return narrow(scalar_traits<fixed16>::sin(widen(f) + scalar_traits<fixed16>::half_pi())); }
	static fixed12 asin(fixed12 f) { return narrow(scalar_traits<fixed16>::asin(widen(f))); }
	static fixed12 acos(fixed12 f) { return narrow(scalar_traits<fixed16>::acos(widen(f))); }
	static fixed12 atan2(fixed12 y, fixed12 x) { return narrow(scalar_traits<fixed16>::atan2(widen(y), widen(x))); }

	static constexpr bool is_real(fixed12) { return true; }

	static constexpr fixed12 min_val(fixed12 a, fixed12 b) { return a.raw < b.raw ? a : b; }
	static constexpr fixed12 max_val(fixed12 a, fixed12 b) { return a.raw < b.raw ? b : a; }
	static constexpr fixed12 clamp(fixed12 low, fixed12 high, fixed12 v) { return min_val(high, max_val(low, v)); }

	static constexpr fixed12 mul(fixed12 a, fixed12 b) { return a * b; }
	static constexpr fixed12 div(fixed12 a, fixed12 b) { return a / b; }
	static constexpr fixed12 madd(fixed12 a, fixed12 b, fixed12 c) { return a * b + c; }
	static constexpr fixed12 square(fixed12 v) { return v * v; }

	static fixed12 make_epsilon(int epsilon_bits) { return fixed12::from_raw(int32_t(1) << epsilon_bits); }
	static fixed12 epsilon_squared(fixed12 epsilon) { return max_val(epsilon * epsilon, fixed12::from_raw(1)); }

	// 4 raw units (~1 mm). Not 1: trace_convex_solid treats a start point within
	// epsilon·½ of a face as inside it, and at 1 raw unit that half rounds to 0, so a
	// body exactly touching a surface reads as overlapping and freezes against it.
	static int default_epsilon_bits() { return 2; }
	static fixed12 default_epsilon() { return make_epsilon(default_epsilon_bits()); }
	static fixed12 default_max_position_component() { return fixed12::from_raw(fixed12::max_raw - fixed12::one_raw); } // ~2047
	// √(2047/3) ≈ 26: a capped vector's |v|² still fits, as fixed16's 104 does.
	static fixed12 default_max_velocity_component() { return fixed12::from_int(26); }
	static fixed12 default_max_angular_velocity_component() { return fixed12::from_int(50); } // rad/s (~8 rev/s)
	static fixed12 default_max_force_component() { return fixed12::from_int(26); }
	// 2^-8 ≈ 0.0039, matching fixed16's default_deactivate_speed.
	static fixed12 default_deactivate_speed(fixed12) { return fixed12::from_raw(16); }

	static constexpr fixed12 cap(fixed12 v, fixed12 limit) { return min_val(limit, max_val(-limit, v)); }
};

namespace detail {
// Bits in x, from 1 for x == 1; x > 0.
inline int bit_length(uint32_t x) {
#if defined(__GNUC__)
	// unsigned long is at least 32 bits; unsigned int may be 16 (the 6502).
	if constexpr (sizeof(unsigned) >= sizeof(uint32_t))
		return 32 - __builtin_clz(x);
	else
		return static_cast<int>(8 * sizeof(unsigned long)) - __builtin_clzl(x);
#else
	int n = 0;
	for (; x; x >>= 1)
		++n;
	return n;
#endif
}

// ceil(sqrt((m + 1) · 256)) for m in [256, 1024): fixed8's sqrt's starting bound.
struct fixed8_sqrt_table {
	uint16_t t[768] {};
	constexpr fixed8_sqrt_table() {
		uint32_t s = 0;
		for (uint32_t m = 256; m < 1024; ++m) {
			while (s * s < (m + 1) * 256)
				++s;
			t[m - 256] = static_cast<uint16_t>(s);
		}
	}
};
inline constexpr fixed8_sqrt_table fixed8_sqrt_bound {};

// fixed8's sine and cosine of raw -255 to 255 (under 1 rad, past any tick's half-angle
// of a spin within the speed cap), each exactly what fixed16's polynomial gives for it,
// as scalar_traits<fixed8>::sin and cos compute it beyond.
struct fixed8_trig_table {
	int16_t s[511] {}, c[511] {};
	constexpr fixed8_trig_table() {
		for (int32_t r = -255; r <= 255; ++r) {
			const fixed16 w = fixed16::from_raw(static_cast<int32_t>(static_cast<uint32_t>(r) << 8));
			s[r + 255] = static_cast<int16_t>((scalar_traits<fixed16>::sin(w).raw + 128) >> 8);
			c[r + 255] = static_cast<int16_t>((scalar_traits<fixed16>::sin(w + scalar_traits<fixed16>::half_pi()).raw + 128) >> 8);
		}
	}
};
inline constexpr fixed8_trig_table fixed8_trig {};
} // namespace detail

// scalar_traits<fixed8>
template <> struct scalar_traits<fixed8> {
	using type = fixed8;

	static constexpr fixed8 one() { return fixed8::from_raw(256); }
	static constexpr fixed8 zero() { return fixed8::from_raw(0); }
	static constexpr fixed8 half() { return fixed8::from_raw(128); }
	static constexpr fixed8 two() { return fixed8::from_raw(512); }
	static constexpr fixed8 three() { return fixed8::from_raw(768); }
	static constexpr fixed8 four() { return fixed8::from_raw(1024); }
	static constexpr fixed8 quarter() { return fixed8::from_raw(64); }
	static constexpr fixed8 third() { return fixed8::from_raw(85); }
	static constexpr fixed8 two_thirds() { return fixed8::from_raw(171); }
	static constexpr fixed8 pi() { return fixed8::from_raw(804); }
	static constexpr fixed8 two_pi() { return fixed8::from_raw(1608); }
	static constexpr fixed8 half_pi() { return fixed8::from_raw(402); }

	static constexpr fixed8 from_milli(int m) { return fixed8::from_milli(m); }
	static constexpr fixed8 from_int(int i) { return fixed8::from_int(i); }
	static constexpr int to_int(fixed8 v) { return v.to_int(); }
	static constexpr float to_float(fixed8 v) { return v.to_float(); }

	static constexpr fixed8 abs(fixed8 v) { return v.raw < 0 ? -v : v; }

	// Exact floor(sqrt(raw · 2^8)): an upper bound from a table, one Newton step and one
	// correction. raw · 2^8 = m · 4^k with m in [256, 1024), so its root is below
	// sqrt(m + 1) · 2^k, which the table holds in sixteenths (rounded up). From any
	// bound at or above the root, the integer Newton step stays at or above it; from
	// this one it lands on the root or one above, as an exhaustive check of every raw
	// against the digit-by-digit root found. It takes one divide where the digit loop
	// took 12 trips, the bulk of a fixed8 length or normalize on a 68020. A platform
	// can supply its own through HOP_FIXED8_SQRT_RAW (raw in, raw root out, 0 for
	// raw ≤ 0).
	static fixed8 sqrt(fixed8 v) {
#if defined(HOP_FIXED8_SQRT_RAW)
		return fixed8::from_raw(HOP_FIXED8_SQRT_RAW(v.raw));
#endif
		if (v.raw <= 0)
			return zero();
		const uint32_t x = static_cast<uint32_t>(v.raw) << 8; // 9 to 23 bits
		const int k = (detail::bit_length(x) - 9) >> 1;
		uint32_t g = ((static_cast<uint32_t>(detail::fixed8_sqrt_bound.t[(x >> (2 * k)) - 256]) << k) + 15) >> 4;
		g = (g + x / g) >> 1;
		if (g * g > x)
			--g;
		return fixed8::from_raw(static_cast<int32_t>(g));
	}

	// Trig through fixed16's polynomials: Q8.8 → Q16.16 is an 8-bit shift each way.
	static fixed16 widen(fixed8 v) { return fixed16::from_raw(static_cast<int32_t>(static_cast<uint32_t>(static_cast<int32_t>(v.raw)) << 8)); }
	static fixed8 narrow(fixed16 v) { return fixed8::from_raw((v.raw + 128) >> 8); }
	// Small angles, the per-tick spin's, from a table of these same results.
	static fixed8 sin(fixed8 f) {
		if (f.raw >= -255 && f.raw <= 255)
			return fixed8::from_raw(detail::fixed8_trig.s[f.raw + 255]);
		return narrow(scalar_traits<fixed16>::sin(widen(f)));
	}
	// cos(x) = sin(x + π/2): fixed16's sine polynomial is good to ~3e-4, its cosine
	// only to ~9e-3 near ±π/2.
	static fixed8 cos(fixed8 f) {
		if (f.raw >= -255 && f.raw <= 255)
			return fixed8::from_raw(detail::fixed8_trig.c[f.raw + 255]);
		return narrow(scalar_traits<fixed16>::sin(widen(f) + scalar_traits<fixed16>::half_pi()));
	}
	static fixed8 asin(fixed8 f) { return narrow(scalar_traits<fixed16>::asin(widen(f))); }
	static fixed8 acos(fixed8 f) { return narrow(scalar_traits<fixed16>::acos(widen(f))); }
	static fixed8 atan2(fixed8 y, fixed8 x) { return narrow(scalar_traits<fixed16>::atan2(widen(y), widen(x))); }

	static constexpr bool is_real(fixed8) { return true; }

	static constexpr fixed8 min_val(fixed8 a, fixed8 b) { return a.raw < b.raw ? a : b; }
	static constexpr fixed8 max_val(fixed8 a, fixed8 b) { return a.raw < b.raw ? b : a; }
	static constexpr fixed8 clamp(fixed8 low, fixed8 high, fixed8 v) { return min_val(high, max_val(low, v)); }

	static constexpr fixed8 mul(fixed8 a, fixed8 b) { return a * b; }
	static constexpr fixed8 div(fixed8 a, fixed8 b) { return a / b; }
	static constexpr fixed8 madd(fixed8 a, fixed8 b, fixed8 c) { return a * b + c; }
	static constexpr fixed8 square(fixed8 v) { return v * v; }

	static fixed8 make_epsilon(int epsilon_bits) { return fixed8::from_raw(int32_t(1) << epsilon_bits); }
	static fixed8 epsilon_squared(fixed8 epsilon) { return max_val(epsilon * epsilon, fixed8::from_raw(1)); }

	// 2 raw units (~8 mm): as fixed12's, epsilon·½ must not round to zero.
	static int default_epsilon_bits() { return 1; }
	static fixed8 default_epsilon() { return make_epsilon(default_epsilon_bits()); }
	static fixed8 default_max_position_component() { return fixed8::from_raw(fixed8::max_raw - fixed8::one_raw); } // ~127
	// √(127/3) ≈ 6: a capped vector's |v|² still fits.
	static fixed8 default_max_velocity_component() { return fixed8::from_int(6); }
	static fixed8 default_max_angular_velocity_component() { return fixed8::from_int(6); } // rad/s (~1 rev/s): |w|² must fit
	static fixed8 default_max_force_component() { return fixed8::from_int(6); }
	// 2^-8 ≈ 0.0039, matching fixed16's default_deactivate_speed: one raw unit.
	static fixed8 default_deactivate_speed(fixed8) { return fixed8::from_raw(1); }

	static constexpr fixed8 cap(fixed8 v, fixed8 limit) { return min_val(limit, max_val(-limit, v)); }
};

} // namespace hop
