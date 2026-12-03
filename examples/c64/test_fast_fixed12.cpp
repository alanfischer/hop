// fast_mul12 against fixed12::mul_raw, exhaustively over the interesting edges and on
// ten million random pairs. Host only: c++ -std=c++17 -I../../include test_fast_fixed12.cpp
#include <cassert>
#include <cstdio>
#include <hop/fixed12.h>

#include "fast_fixed12.h"

int main() {
	uint32_t x = 2463534242u;
	auto rnd = [&]() {
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		const int shift = static_cast<int>(x >> 27) % 24; // all magnitudes
		return hop::fixed12::wrap(static_cast<int32_t>(x) >> (8 + shift));
	};
	const int32_t edge[] = { 0, 1, -1, 2048, -2048, 2047, -2049, 4096, -4096, 4095, hop::fixed12::max_raw, hop::fixed12::min_raw, hop::fixed12::min_raw + 1 };
	long n = 0;
	for (int32_t a : edge)
		for (int32_t b : edge) {
			assert(fast_mul12_c(a, b) == hop::fixed12::mul_raw(a, b));
			++n;
		}
	for (int32_t a = -5000; a <= 5000; a += 7)
		for (int32_t b = -5000; b <= 5000; b += 13) {
			assert(fast_mul12_c(a, b) == hop::fixed12::mul_raw(a, b));
			++n;
		}
	for (int i = 0; i < 10000000; ++i) {
		const int32_t a = rnd(), b = rnd();
		assert(fast_mul12_c(a, b) == hop::fixed12::mul_raw(a, b));
		++n;
	}
	printf("fast_mul12_c matches fixed12::mul_raw on %ld pairs\n", n);
	return 0;
}
