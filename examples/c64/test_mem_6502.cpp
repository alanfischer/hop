// mem_6502.s's memcpy and __memset against byte loops, on the simulator: every length
// from 0 to 600 (both sides of 128 and of whole pages), at odd offsets, with the
// bytes around each copy or fill checked untouched. Run by `./build.sh check`.
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static uint8_t a[700], b[700], ref[700];
static volatile uint8_t * const vref = ref; // the reference loops stay loops (else the
                                             // compiler makes them memcpy and memset)
static volatile uint16_t vn; // lengths the compiler can't see, so it calls the library
static volatile uint8_t vv;

static void pattern(volatile uint8_t * p, uint8_t seed) {
	for (uint16_t i = 0; i < sizeof a; ++i) p[i] = uint8_t(i * 7 + seed);
}

int main() {
	long bad = 0;
	for (uint16_t n = 0; n <= 600; ++n) {
		const uint16_t off = n % 5, from = (n * 3) % 7;
		vn = n;
		// memcpy, returning dest
		pattern(a, 1);
		pattern(b, 99);
		pattern(vref, 1);
		for (uint16_t i = 0; i < n; ++i) vref[off + i] = b[from + i];
		if (memcpy(a + off, b + from, vn) != a + off || memcmp(a, ref, sizeof a)) {
			if (bad++ < 10) printf("MISMATCH memcpy %u\n", n);
		}
		// memset
		vv = uint8_t(n * 13 + 5);
		pattern(a, 3);
		pattern(vref, 3);
		for (uint16_t i = 0; i < n; ++i) vref[off + i] = uint8_t(n * 13 + 5);
		memset(a + off, vv, vn);
		if (memcmp(a, ref, sizeof a)) {
			if (bad++ < 10) printf("MISMATCH memset %u\n", n);
		}
	}
	printf("memcpy, memset: %ld mismatches\n", bad);
	return bad != 0;
}
