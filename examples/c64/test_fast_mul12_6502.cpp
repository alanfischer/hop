// The 6502 assembly multiply against the C one (which test_fast_mul12.cpp checks
// against fixed12 on the host), run on the 6502 simulator. See build.sh.
#include <stdio.h>
#include <stdlib.h>

#include "fast_mul12.h"

static int32_t wrap24(int32_t v) { return static_cast<int32_t>(static_cast<uint32_t>(v) << 8) >> 8; }

int main() {
	static const int32_t edge[] = { 0, 1, -1, 2048, -2048, 2047, -2049, 4096, -4096, 4095, 255, 256, -256, 65535, 65536, -65536, 0x7FFFFF, -0x800000, -0x7FFFFF };
	long n = 0, bad = 0;
	auto check = [&](int32_t a, int32_t b) {
		const int32_t want = fast_mul12_c(a, b), got = fast_mul12_6502(a, b);
		if (want != got && bad++ < 10)
			printf("MISMATCH %ld * %ld: asm %ld, c %ld\n", (long)a, (long)b, (long)got, (long)want);
		++n;
	};
	for (int32_t a : edge)
		for (int32_t b : edge)
			check(a, b);
	uint32_t x = 2463534242u;
	for (int i = 0; i < 30000; ++i) {
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		const int32_t a = wrap24(static_cast<int32_t>(x) >> (8 + (x >> 27) % 24));
		x ^= x << 13;
		x ^= x >> 17;
		x ^= x << 5;
		const int32_t b = wrap24(static_cast<int32_t>(x) >> (8 + (x >> 27) % 24));
		check(a, b);
	}
	// Cycles, on values like the simulation's (most under 16 in magnitude).
	static volatile int32_t v[8] = { 2457, -40182, 409, 12288, -3277, 820, 16384, -6144 };
	int32_t acc = 0;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_mul12_6502(v[i & 7], v[(i * 3 + 1) & 7]);
	const unsigned long asm_cycles = clock() / 64;
	reset_clock();
	for (int i = 0; i < 64; ++i)
		acc += fast_mul12_c(v[i & 7], v[(i * 3 + 1) & 7]);
	const unsigned long c_cycles = clock() / 64;
	printf("%ld pairs, %ld mismatches; cycles per multiply: assembly %lu, C %lu%s\n", n, bad, asm_cycles, c_cycles, acc == 42 ? " " : "");
	return bad != 0;
}
