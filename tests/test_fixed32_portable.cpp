// fixed32's portable 128-bit fallback (for compilers without __int128, like the
// 6502's llvm-mos) against __int128 itself, on random and extreme values.
#define HOP_FIXED32_PORTABLE
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <hop/fixed32.h>

#if defined(__SIZEOF_INT128__)
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static int64_t next() {
	rng ^= rng << 13;
	rng ^= rng >> 7;
	rng ^= rng << 17;
	// Mix magnitudes: full-range values and small ones, both signs.
	const int shift = static_cast<int>(rng >> 58); // 0..63
	return static_cast<int64_t>(rng) >> shift;
}

int main() {
	printf("test_fixed32_portable:\n");
	const int64_t edge[] = { 0, 1, -1, 2, -2, INT64_MAX, INT64_MIN, INT64_MIN + 1, int64_t(1) << 32, -(int64_t(1) << 32), 0x7FFFFFFF, -0x80000000LL };
	auto check = [](int64_t a, int64_t b) {
		const int64_t want_mul = static_cast<int64_t>((static_cast<__int128>(a) * b) >> 32);
		assert(hop::detail::mul_shr32(a, b) == want_mul);
		if (b != 0 && !(a == INT64_MIN && b == -1)) {
			const __int128 num = static_cast<__int128>(static_cast<unsigned __int128>(a) << 32);
			assert(hop::detail::shl32_div(a, b) == static_cast<int64_t>(num / b));
		}
	};
	for (int64_t a : edge)
		for (int64_t b : edge)
			check(a, b);
	for (int i = 0; i < 1000000; ++i)
		check(next(), next());
	printf("  mul_shr32 / shl32_div match __int128: OK\n");
	return 0;
}
#else
int main() {
	printf("test_fixed32_portable: no __int128 to compare against; skipped\n");
	return 0;
}
#endif
