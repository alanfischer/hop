// The 6502 assembly fixed12 routines against their references, run on the 6502
// simulator (see build.sh): the multiply against its C twin fast_mul12_c (which
// test_fast_fixed12.cpp checks against fixed12 on the host), and the divide and
// square root against hop's own portable code, compiled here for the 6502 too.
#include <stdio.h>
#include <stdlib.h>

#include "fast_fixed12.h"
#include <hop/scalar_traits.h>

static int32_t wrap24(int32_t v) { return static_cast<int32_t>(static_cast<uint32_t>(v) << 8) >> 8; }

static uint32_t x = 2463534242u;
static int32_t rnd() { // a 24-bit value of any magnitude
	x ^= x << 13;
	x ^= x >> 17;
	x ^= x << 5;
	return wrap24(static_cast<int32_t>(x) >> (8 + (x >> 27) % 24));
}

static long n_checked, n_bad;
static void expect(const char * what, int32_t a, int32_t b, int32_t got, int32_t want) {
	++n_checked;
	if (got != want && n_bad++ < 10)
		printf("MISMATCH %s(%ld, %ld): asm %ld, reference %ld\n", what, (long)a, (long)b, (long)got, (long)want);
}

int main() {
	using hop::fixed12;
	static const int32_t edge[] = { 0, 1, -1, 2, 2048, -2048, 2047, -2049, 4096, -4096, 4095, 255, 256, -256, 65535, 65536, -65536, 0x7FFFFF, -0x800000, -0x7FFFFF };
	for (int32_t a : edge)
		for (int32_t b : edge) {
			expect("mul", a, b, fast_mul12_6502(a, b), fast_mul12_c(a, b));
			expect("div", a, b, fast_div12(a, b), fixed12::div_raw(a, b));
		}
	for (int32_t a : edge)
		expect("sqrt", a, 0, fast_sqrt12(a), hop::scalar_traits<fixed12>::sqrt(fixed12::from_raw(a)).raw);
	for (int i = 0; i < 20000; ++i) {
		const int32_t a = rnd(), b = rnd();
		expect("mul", a, b, fast_mul12_6502(a, b), fast_mul12_c(a, b));
		expect("div", a, b, fast_div12(a, b), fixed12::div_raw(a, b));
		expect("sqrt", a, 0, fast_sqrt12(a), hop::scalar_traits<fixed12>::sqrt(fixed12::from_raw(a)).raw);
	}
	for (int32_t r = 1; r < fixed12::max_raw; r += 4093) // every magnitude of square root
		expect("sqrt", r, 0, fast_sqrt12(r), hop::scalar_traits<fixed12>::sqrt(fixed12::from_raw(r)).raw);

	// Cycles, on values like the simulation's (most under 16 in magnitude).
	static volatile int32_t v[8] = { 2457, -40182, 409, 12288, -3277, 820, 16384, -6144 };
	int32_t acc = 0;
	unsigned long c[5];
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_mul12_6502(v[i & 7], v[(i * 3 + 1) & 7]);
	c[0] = clock() / 64;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_mul12_c(v[i & 7], v[(i * 3 + 1) & 7]);
	c[1] = clock() / 64;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_div12(v[i & 7], v[(i * 3 + 1) & 7]);
	c[2] = clock() / 64;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fixed12::div_raw(v[i & 7], v[(i * 3 + 1) & 7]);
	c[3] = clock() / 64;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_sqrt12(v[i & 7] < 0 ? -v[i & 7] : v[i & 7]);
	c[4] = clock() / 64;
	printf("%ld checks, %ld mismatches\n", n_checked, n_bad);
	printf("cycles: multiply %lu (C %lu), divide %lu (llvm-mos %lu), square root %lu%s\n", c[0], c[1], c[2], c[3], c[4], acc == 42 ? " " : "");
	return n_bad != 0;
}
