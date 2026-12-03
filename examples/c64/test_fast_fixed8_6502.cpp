// The 6502 assembly fixed8 routines (fast_fixed8_6502.s) against hop's own fixed8
// code, compiled here for the 6502 too, on the simulator (./build.sh check): edge
// values, random pairs, and every square root. Also their cycles.
#include <stdio.h>
#include <stdlib.h>

#include "fast_fixed8.h"
#include <hop/scalar_traits.h>

static uint32_t x = 2463534242u;
static int16_t rnd() { // a 16-bit value of any magnitude
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return static_cast<int16_t>(static_cast<int32_t>(x) >> (16 + (x >> 28) % 16));
}

static long n_checked, n_bad;
static void expect(const char * what, int16_t a, int16_t b, int16_t got, int16_t want) {
	++n_checked;
	if (got != want && n_bad++ < 10)
		printf("MISMATCH %s(%d, %d): asm %d, reference %d\n", what, a, b, got, want);
}

static unsigned long c_mul, c_div, c_sqrt, n_mul, n_div, n_sqrt;
static void check(int16_t a, int16_t b) {
	using hop::fixed8;
	unsigned long t = clock();
	const int16_t m = fast_mul8_6502(a, b);
	c_mul += clock() - t, ++n_mul;
	expect("mul", a, b, m, static_cast<int16_t>(fixed8::mul_raw(a, b)));
	t = clock();
	const int16_t d = fast_div8_6502(a, b);
	c_div += clock() - t, ++n_div;
	expect("div", a, b, d, static_cast<int16_t>(fixed8::div_raw(a, b)));
}

int main() {
	static const int16_t edge[] = { 0, 1, -1, 2, -2, 127, 128, 129, 255, 256, 257, -255, -256, -257, 512, -512, 32767, -32768, -32767, 12345, -12345 };
	for (int16_t a : edge)
		for (int16_t b : edge)
			check(a, b);
	for (int k = 0; k < 20000; ++k)
		check(rnd(), rnd());
	for (int32_t r = -2; r <= 32767; ++r) {
		const unsigned long t = clock();
		const int16_t s = fast_sqrt8_6502(static_cast<int16_t>(r));
		c_sqrt += clock() - t, ++n_sqrt;
		expect("sqrt", static_cast<int16_t>(r), 0, s, hop::scalar_traits<hop::fixed8>::sqrt(hop::fixed8::from_raw(r)).raw);
	}
	printf("%ld checks, %ld mismatches\n", n_checked, n_bad);
	printf("cycles: multiply %lu, divide %lu, square root %lu (mean, the call included)\n", c_mul / n_mul, c_div / n_div, c_sqrt / n_sqrt);
	return n_bad != 0;
}
