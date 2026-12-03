#include <cassert>
#include <cmath>
#include <cstdio>
#include <hop/hop.h>

using namespace hop;
using tr = scalar_traits<fixed12>;

static void test_basic_arithmetic() {
	auto a = fixed12::from_int(3);
	auto b = fixed12::from_int(4);
	assert((a + b) == fixed12::from_int(7));
	assert((a - b) == fixed12::from_int(-1));
	assert((a * b) == fixed12::from_int(12));
	assert((b / a).raw == 5461); // 4/3 truncated
	assert(fixed12::from_int(-5).to_int() == -5);
	assert((a * 2) == fixed12::from_int(6));
	assert((-2 * a) == fixed12::from_int(-6));
	printf("  basic arithmetic: OK\n");
}

// Multiply rounds to nearest; truncation would bias every product toward −∞.
static void test_mul_rounds_to_nearest() {
	const fixed12 third = tr::third();                  // raw 1365
	assert((third * third).raw == 455);                 // 1365²/4096 = 454.9 → 455
	assert((-third * third).raw == -455);               // -454.9 → -455, not -455 by floor luck
	assert((fixed12::from_raw(3) * tr::half()).raw == 2); // 1.5 → 2
	assert((fixed12::from_raw(1) * tr::half()).raw == 1); // 0.5 → 1 (ties toward +∞)
	printf("  multiply rounds to nearest: OK\n");
}

// Every result wraps to 24 bits, the same on every platform.
static void test_wraps_at_24_bits() {
	const fixed12 big = fixed12::from_raw(fixed12::max_raw);
	assert((big + fixed12::from_raw(1)).raw == fixed12::min_raw);
	assert(fixed12::from_int(2047).raw == 2047 * 4096);
	assert(fixed12::from_int(2048).raw == fixed12::min_raw); // just past the range
	assert((fixed12::from_int(64) * fixed12::from_int(64)).raw == 0); // 4096 = 2^24 raw wraps to 0
	printf("  wraps at 24 bits: OK\n");
}

static void test_division_by_zero_saturates() {
	assert((fixed12::from_int(1) / fixed12()).raw == fixed12::max_raw);
	assert((fixed12::from_int(-1) / fixed12()).raw == fixed12::min_raw);
	printf("  division by zero saturates: OK\n");
}

static void test_from_milli_rounds() {
	assert(fixed12::from_milli(1000) == tr::one());
	assert(fixed12::from_milli(500) == tr::half());
	assert(fixed12::from_milli(-9810).raw == -40182); // -9.81·4096 = -40181.76
	assert(fixed12::from_milli(16).raw == 66);        // 65.5 → 66
	printf("  from_milli: OK\n");
}

// sqrt is the exact floor of the true root, across the whole range.
static void test_sqrt_exact() {
	for (int32_t r = 1; r < fixed12::max_raw; r += 997) {
		const int32_t s = tr::sqrt(fixed12::from_raw(r)).raw;
		const double want = std::floor(std::sqrt(static_cast<double>(r) * 4096.0));
		assert(s == static_cast<int32_t>(want));
	}
	assert(tr::sqrt(fixed12::from_int(4)) == fixed12::from_int(2));
	assert(tr::sqrt(fixed12::from_int(-4)) == fixed12());
	printf("  sqrt exact: OK\n");
}

static void test_trig() {
	for (int deg = -170; deg <= 170; deg += 10) {
		const double rad = deg * 3.14159265358979 / 180.0;
		const fixed12 a = fixed12::from_float(static_cast<float>(rad));
		assert(std::fabs(tr::sin(a).to_float() - std::sin(rad)) < 0.003);
		assert(std::fabs(tr::cos(a).to_float() - std::cos(rad)) < 0.003);
	}
	printf("  trig: OK\n");
}

// The guards that compare against epsilon·½ must see a nonzero half.
static void test_epsilon_half_is_nonzero() {
	assert((tr::default_epsilon() * tr::half()).raw > 0);
	assert(tr::epsilon_squared(tr::default_epsilon()).raw >= 1);
	printf("  epsilon half nonzero: OK\n");
}

static std::shared_ptr<solid<fixed12>> make_floor(simulator<fixed12> & sim) {
	auto floor = std::make_shared<solid<fixed12>>();
	floor->set_infinite_mass();
	floor->set_coefficient_of_gravity(fixed12());
	material<fixed12> m;
	m.restitution = tr::one();
	floor->set_material(m);
	floor->add_shape(std::make_shared<shape<fixed12>>(aa_box<fixed12>(vec3<fixed12>(-tr::from_int(3), -tr::from_int(3), -tr::one()),
	                                                                vec3<fixed12>(tr::from_int(3), tr::from_int(3), fixed12()))));
	sim.add_solid(floor);
	return floor;
}

static std::shared_ptr<solid<fixed12>> drop(simulator<fixed12> & sim, std::shared_ptr<shape<fixed12>> sh) {
	auto b = std::make_shared<solid<fixed12>>();
	b->set_mass(tr::one());
	auto bm = b->get_material();
	bm.restitution = tr::one();
	bm.combine = restitution_combine::minimum;
	bm.static_friction = bm.dynamic_friction = fixed12();
	b->set_material(bm);
	b->add_shape(sh);
	b->set_position(vec3<fixed12>(fixed12(), fixed12(), tr::from_int(2)));
	sim.add_solid(b);
	return b;
}

// A perfectly elastic body dropped on the floor keeps bouncing to the same height.
// With a truncating multiply it lost ~0.5% a bounce at this step; with a 1-raw
// epsilon an octahedron landing vertex-down froze on the floor.
static void test_elastic_bounce_keeps_height() {
	convex_solid<fixed12> octa;
	const fixed12 n = tr::one() / tr::sqrt(tr::from_int(3));
	const fixed12 d = tr::half() * n;
	for (int i = 0; i < 8; ++i)
		octa.planes.push_back({ { (i & 4) ? -n : n, (i & 2) ? -n : n, (i & 1) ? -n : n }, d });
	std::shared_ptr<shape<fixed12>> shapes[] = {
		std::make_shared<shape<fixed12>>(sphere<fixed12>(tr::half())),
		std::make_shared<shape<fixed12>>(aa_box<fixed12>(vec3<fixed12>(-tr::half(), -tr::half(), -tr::half()), vec3<fixed12>(tr::half(), tr::half(), tr::half()))),
		std::make_shared<shape<fixed12>>(octa),
	};
	const char * names[] = { "sphere", "box", "octahedron" };
	for (int k = 0; k < 3; ++k) {
		simulator<fixed12> sim;
		make_floor(sim);
		auto b = drop(sim, shapes[k]);
		float prev = b->get_position().z.to_float(), apex_min = 1e9f, apex_max = 0;
		bool rising = false;
		int apexes = 0, frozen = 0;
		for (int t = 0; t < 375; ++t) { // 6 s at 16 ms
			sim.update(tr::from_milli(16));
			const float z = b->get_position().z.to_float();
			if (z > prev)
				rising = true;
			else if (rising && z < prev) {
				apex_min = std::fmin(apex_min, prev);
				apex_max = std::fmax(apex_max, prev);
				++apexes;
				rising = false;
			}
			if (z == prev && std::fabs(b->get_velocity().z.to_float()) > 0.5f)
				++frozen;
			prev = z;
		}
		printf("    %-10s apexes %d in [%.3f, %.3f], frozen ticks %d\n", names[k], apexes, apex_min, apex_max, frozen);
		assert(apexes >= 4);
		assert(apex_min > 1.97f && apex_max < 2.03f);
		assert(frozen == 0);
	}
	printf("  elastic bounce keeps its height: OK\n");
}

int main() {
	printf("test_fixed12:\n");
	test_basic_arithmetic();
	test_mul_rounds_to_nearest();
	test_wraps_at_24_bits();
	test_division_by_zero_saturates();
	test_from_milli_rounds();
	test_sqrt_exact();
	test_trig();
	test_epsilon_half_is_nonzero();
	test_elastic_bounce_keeps_height();
	printf("All fixed12 tests passed.\n");
	return 0;
}
