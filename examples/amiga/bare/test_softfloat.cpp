// test_softfloat.cpp — softfloat.h against the PC's hardware float, bit for bit, on
// random normal numbers across the range a scene's constants use, and a wider one.
//
//   c++ -std=c++17 -O2 test_softfloat.cpp -o test_softfloat && ./test_softfloat

#include <cmath>
#include <cstdio>
#include <cstring>
#include <random>

#include "softfloat.h"

static uint32_t bits(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }
static uint64_t bits(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }

int main() {
	std::mt19937_64 rng(1);
	long bad = 0, n = 0;
	auto check = [&](const char * what, uint32_t got, uint32_t want, double a, double b) {
		++n;
		if (got != want && bad++ < 10) printf("%s(%.9g, %.9g): got %08x, want %08x\n", what, a, b, got, want);
	};
	for (int range = 0; range < 2; ++range) {
		std::uniform_real_distribution<double> mag(range ? -60.0 : -12.0, range ? 60.0 : 12.0);
		auto random = [&]() {
			double v = std::exp2(mag(rng)) * (rng() & 1 ? -1 : 1);
			if ((rng() & 7) == 0) v = double(int64_t(rng() % 2001) - 1000) / ((rng() & 3) ? 1000.0 : 8.0); // round decimals
			return v;
		};
		for (int i = 0; i < 2000000; ++i) {
			const double da = random(), db = random();
			const float a = float(da), b = float(db);
			check("from_double", sf::from_double(bits(da)), bits(a), da, 0);
			check("add", sf::add(bits(a), bits(b)), bits(a + b), a, b);
			check("add_neg", sf::add(bits(a), bits(-a * 0.75f)), bits(a + -a * 0.75f), a, -a * 0.75f);
			check("mul", sf::mul(bits(a), bits(b)), bits(a * b), a, b);
			check("less", sf::less(bits(a), bits(b)), a < b, a, b);
			if (std::fabs(a) < 2e9f) check("to_int", uint32_t(sf::to_int(bits(a))), uint32_t(int32_t(a)), a, 0);
		}
	}
	check("add_cancel", sf::add(bits(1.5f), bits(-1.5f)), bits(0.0f), 1.5, -1.5);
	check("less_zeros", sf::less(bits(-0.0f), bits(0.0f)), 0, -0.0, 0.0);
	printf("%ld checks, %ld wrong\n", n, bad);
	return bad != 0;
}
