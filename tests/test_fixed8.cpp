#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>

using namespace hop;
using tr = scalar_traits<fixed8>;

static void test_basic_arithmetic() {
	auto a = fixed8::from_int(3);
	auto b = fixed8::from_int(4);
	assert((a + b) == fixed8::from_int(7));
	assert((a - b) == fixed8::from_int(-1));
	assert((a * b) == fixed8::from_int(12));
	assert((b / a).raw == 341); // 4/3 truncated
	assert(fixed8::from_int(-5).to_int() == -5);
	assert((a * 2) == fixed8::from_int(6));
	assert((-2 * a) == fixed8::from_int(-6));
	assert(sizeof(fixed8) == 2);
	printf("  basic arithmetic: OK\n");
}

// Multiply rounds to nearest, ties toward +∞, as fixed12's does.
static void test_mul_rounds_to_nearest() {
	assert((fixed8::from_raw(3) * tr::half()).raw == 2);   // 1.5 → 2
	assert((fixed8::from_raw(1) * tr::half()).raw == 1);   // 0.5 → 1
	assert((fixed8::from_raw(-3) * tr::half()).raw == -1); // -1.5 → -1 (toward +∞)
	assert((tr::third() * tr::third()).raw == 28);         // 85²/256 = 28.2 → 28
	printf("  multiply rounds to nearest: OK\n");
}

// Every result wraps to 16 bits, the same on every platform.
static void test_wraps_at_16_bits() {
	const fixed8 big = fixed8::from_raw(fixed8::max_raw);
	assert((big + fixed8::from_raw(1)).raw == fixed8::min_raw);
	assert(fixed8::from_int(127).raw == 127 * 256);
	assert(fixed8::from_int(128).raw == fixed8::min_raw); // just past the range
	assert((fixed8::from_int(16) * fixed8::from_int(16)).raw == 0); // 256 = 2^16 raw wraps to 0
	printf("  wraps at 16 bits: OK\n");
}

static void test_division_by_zero_saturates() {
	assert((fixed8::from_int(1) / fixed8()).raw == fixed8::max_raw);
	assert((fixed8::from_int(-1) / fixed8()).raw == fixed8::min_raw);
	printf("  division by zero saturates: OK\n");
}

static void test_from_milli_rounds() {
	assert(fixed8::from_milli(1000) == tr::one());
	assert(fixed8::from_milli(500) == tr::half());
	assert(fixed8::from_milli(-9810).raw == -2511); // -9.81·256 = -2511.36
	assert(fixed8::from_milli(16).raw == 4);        // 4.096 → 4
	printf("  from_milli: OK\n");
}

// Multiply and divide against the definitions, worked out in double, over every
// magnitude pattern and the extremes: the reference a platform routine must match.
static void test_mul_div_match_definition() {
	static const int32_t edge[] = { 0, 1, -1, 2, -2, 127, 128, 129, 255, 256, 257, -255, -256, -257, 32767, -32768, -32767, 12345, -12345 };
	long checked = 0;
	auto check = [&](int32_t a, int32_t b) {
		const double p = std::floor(static_cast<double>(a) * b / 256.0 + 0.5);
		const int32_t want_mul = static_cast<int16_t>(static_cast<uint16_t>(static_cast<int64_t>(p)));
		assert((fixed8::from_raw(a) * fixed8::from_raw(b)).raw == want_mul);
		int32_t want_div;
		if (b == 0)
			want_div = a >= 0 ? fixed8::max_raw : fixed8::min_raw;
		else
			want_div = static_cast<int16_t>(static_cast<uint16_t>(static_cast<int64_t>(std::trunc(static_cast<double>(a) * 256.0 / b))));
		assert((fixed8::from_raw(a) / fixed8::from_raw(b)).raw == want_div);
		++checked;
	};
	for (int32_t a : edge)
		for (int32_t b : edge)
			check(a, b);
	uint32_t x = 1;
	for (int k = 0; k < 200000; ++k) {
		x ^= x << 13, x ^= x >> 17, x ^= x << 5;
		check(static_cast<int16_t>(x), static_cast<int16_t>(x >> 16));
	}
	printf("  multiply and divide match their definitions: %ld pairs, OK\n", checked);
}

// sqrt is the exact floor of the true root, for every raw value.
static void test_sqrt_exact() {
	for (int32_t r = 1; r <= fixed8::max_raw; ++r) {
		const int32_t s = tr::sqrt(fixed8::from_raw(r)).raw;
		const double want = std::floor(std::sqrt(static_cast<double>(r) * 256.0));
		assert(s == static_cast<int32_t>(want));
	}
	assert(tr::sqrt(fixed8::from_int(4)) == fixed8::from_int(2));
	assert(tr::sqrt(fixed8::from_int(-4)) == fixed8());
	printf("  sqrt exact: OK\n");
}

static void test_trig() {
	for (int deg = -170; deg <= 170; deg += 10) {
		const double rad = deg * 3.14159265358979 / 180.0;
		const fixed8 a = fixed8::from_float(static_cast<float>(rad));
		assert(std::fabs(tr::sin(a).to_float() - std::sin(rad)) < 0.01);
		assert(std::fabs(tr::cos(a).to_float() - std::cos(rad)) < 0.01);
	}
	printf("  trig: OK\n");
}

// The guards that compare against epsilon·½ must see a nonzero half.
static void test_epsilon_half_is_nonzero() {
	assert((tr::default_epsilon() * tr::half()).raw > 0);
	assert(tr::epsilon_squared(tr::default_epsilon()).raw >= 1);
	printf("  epsilon half nonzero: OK\n");
}

// A convex_solid's vertex enumeration must keep its corners. 1 mm is a quarter of a
// raw step here, so a 1 mm tolerance rounds to zero; the octahedron's 1/sqrt(3)
// normals put every true corner one step outside its fourth plane, and a zero
// tolerance used to reject all six, leaving a convex with no vertices (no bound, a
// point for support, and no hit at all once it rotates).
static void test_octahedron_keeps_its_vertices() {
	assert(vertex_epsilon<fixed8>().raw >= 1);
	convex_solid<fixed8> cs;
	const fixed8 n = tr::one() / tr::sqrt(fixed8::from_int(3));
	const fixed8 d = fixed8::from_milli(500) * n;
	for (int sx = 1; sx >= -1; sx -= 2)
		for (int sy = 1; sy >= -1; sy -= 2)
			for (int sz = 1; sz >= -1; sz -= 2)
				cs.planes.push_back({ { n * sx, n * sy, n * sz }, d });
	vec3<fixed8> down;
	support(down, cs, vec3<fixed8>(fixed8 {}, fixed8 {}, -tr::one()));
	assert(!cs.vertices.empty());
	assert(down.z < fixed8::from_milli(-450)); // the bottom tip, near -0.5
	printf("  octahedron keeps its vertices: OK\n");
}

int main() {
	printf("test_fixed8:\n");
	test_basic_arithmetic();
	test_mul_rounds_to_nearest();
	test_wraps_at_16_bits();
	test_division_by_zero_saturates();
	test_from_milli_rounds();
	test_mul_div_match_definition();
	test_sqrt_exact();
	test_trig();
	test_epsilon_half_is_nonzero();
	test_octahedron_keeps_its_vertices();
	printf("All fixed8 tests passed.\n");
	return 0;
}
