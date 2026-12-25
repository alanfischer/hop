#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <hop/hop.h>

using namespace hop;

template <typename T> static void test_basic_ops() {
	using tr = scalar_traits<T>;
	vec3<T> a { tr::one(), tr::two(), tr::three() };
	vec3<T> b { tr::one(), tr::one(), tr::one() };
	vec3<T> r;

	add(r, a, b);
	assert(r.x == tr::two());
	assert(r.y == tr::three());

	sub(r, a, b);
	assert(r.x == T {});
	assert(r.y == tr::one());

	mul(r, a, tr::two());
	assert(r.x == tr::two());

	printf("  vec3 basic ops: OK\n");
}

template <typename T> static void test_dot_cross() {
	using tr = scalar_traits<T>;
	vec3<T> x { tr::one(), T {}, T {} };
	vec3<T> y { T {}, tr::one(), T {} };

	T d = dot(x, y);
	assert(d == T {});

	vec3<T> r;
	cross(r, x, y);
	// x cross y = z
	assert(r.z == tr::one());
	assert(r.x == T {});
	assert(r.y == T {});

	printf("  vec3 dot/cross: OK\n");
}

template <typename T> static void test_length_normalize() {
	using tr = scalar_traits<T>;
	vec3<T> v { tr::three(), tr::four(), T {} };
	T len = length(v);
	float flen = tr::to_float(len);
	assert(flen > 4.9f && flen < 5.1f);

	normalize(v);
	T len2 = length(v);
	float flen2 = tr::to_float(len2);
	assert(flen2 > 0.95f && flen2 < 1.05f);

	printf("  vec3 length/normalize: OK\n");
}

// length() overflows to inf past ~1e19 in float; normalize must still give a unit vector.
template <typename T> static void test_normalize_huge() {
	const T big = T(1e20);
	const vec3<T> axes[] = { { big, 0, 0 }, { 0, -big, 0 }, { 0, 0, big } };
	for (const auto & a : axes) {
		vec3<T> r;
		normalize(r, a);
		assert(std::fabs(length(r) - 1) < 1e-6);
		assert(std::fabs(dot(r, a) / big - 1) < 1e-6);

		vec3<T> v = a;
		normalize(v);
		assert(v == r);

		v = a;
		bool ok = normalize_carefully(v, T {});
		assert(ok && v == r);
		ok = normalize_carefully(v, a, T {});
		assert(ok && v == r);
	}

	vec3<T> r;
	normalize(r, vec3<T>(T(3e19), T(4e19), 0));
	assert(std::fabs(r.x - T(0.6)) < 1e-6 && std::fabs(r.y - T(0.8)) < 1e-6 && r.z == 0);

	printf("  vec3 normalize huge: OK\n");
}

template <typename T> static void test_in_trace_range() {
	using tr = scalar_traits<T>;
	segment<T> s;
	s.origin = { 0, 0, 0 };
	s.direction = { tr::max_trace_component(), 0, 0 };
	assert(in_trace_range(s));
	s.direction.x = tr::max_trace_component() * 2;
	assert(!in_trace_range(s));
	s.direction.x = 0;
	s.direction.y = std::numeric_limits<T>::infinity();
	assert(!in_trace_range(s));
	s.direction.y = std::numeric_limits<T>::quiet_NaN();
	assert(!in_trace_range(s));
	s.direction.y = 0;
	s.origin.z = std::numeric_limits<T>::infinity();
	assert(!in_trace_range(s));
	printf("  segment in_trace_range: OK\n");
}

static void test_in_trace_range_fixed16() {
	segment<fixed16> s;
	s.origin = { fixed16::from_int(30000), {}, {} };
	s.direction = { fixed16::from_int(2000), {}, {} };
	assert(in_trace_range(s));
	s.direction.x = fixed16::from_int(3000); // end point 33000 wraps
	assert(!in_trace_range(s));
	s.origin.x = fixed16::from_int(-30000);
	s.direction.x = fixed16::from_int(-3000);
	assert(!in_trace_range(s));
	s.direction.x = fixed16::from_int(3000);
	assert(in_trace_range(s));
	printf("  segment in_trace_range: OK\n");
}

// The exact edges of the range, on each axis: raw values lo..hi, whatever holds them.
template <typename T> static void test_in_trace_range_edges(decltype(T::raw) lo, decltype(T::raw) hi) {
	const T zero {}, one = T::from_raw(1), minus_one = T::from_raw(-1);
	for (int axis = 0; axis < 3; ++axis) {
		auto fits = [axis](T o, T d) {
			segment<T> s {};
			(axis == 0 ? s.origin.x : axis == 1 ? s.origin.y : s.origin.z) = o;
			(axis == 0 ? s.direction.x : axis == 1 ? s.direction.y : s.direction.z) = d;
			return in_trace_range(s);
		};
		const T top = T::from_raw(hi), bottom = T::from_raw(lo);
		assert(fits(top, zero) && fits(top, minus_one) && fits(top, bottom));
		assert(fits(bottom, zero) && fits(bottom, one) && fits(bottom, top));
		assert(fits(zero, top) && fits(zero, bottom));
		assert(!fits(top, one) && !fits(one, top) && !fits(top, top));
		assert(!fits(bottom, minus_one) && !fits(minus_one, bottom) && !fits(bottom, bottom));
	}
	printf("  segment in_trace_range edges: OK\n");
}

int main() {
	printf("test_vec3 (float):\n");
	test_basic_ops<float>();
	test_dot_cross<float>();
	test_length_normalize<float>();
	test_normalize_huge<float>();
	test_in_trace_range<float>();

	printf("test_vec3 (double):\n");
	test_normalize_huge<double>();
	test_in_trace_range<double>();

	printf("test_vec3 (fixed16):\n");
	test_basic_ops<fixed16>();
	test_dot_cross<fixed16>();
	test_length_normalize<fixed16>();
	test_in_trace_range_fixed16();

	printf("in_trace_range (fixed8, 12, 16, 32):\n");
	test_in_trace_range_edges<fixed8>(INT16_MIN, INT16_MAX);
	test_in_trace_range_edges<fixed12>(-(int32_t(1) << 23), (int32_t(1) << 23) - 1);
	test_in_trace_range_edges<fixed16>(INT32_MIN, INT32_MAX);
	test_in_trace_range_edges<fixed32>(INT64_MIN, INT64_MAX);

	printf("ALL PASSED\n");
	return 0;
}
