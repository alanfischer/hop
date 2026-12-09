#pragma once

// fixed16's multiply in one 68020 instruction, plugged in through fixed16's
// HOP_FIXED16_MUL_RAW hook: -include fast_fixed16_68020.h -DHOP_FIXED16_MUL_RAW=fast_mul16.
//
// GCC builds (int64_t)a * b on a 68020 from three 43-cycle multiplies (two muls.l for
// the cross terms and a mulu.l) and the code to sign-extend their operands; muls.l
// with a register pair gives the whole signed 64-bit product at once. fixed16's result
// is the product's middle 32 bits, the same bits hop's own code gives.

#include <cstdint>

static inline int32_t fast_mul16(int32_t a, int32_t b) {
#if defined(__mc68020__) || defined(__mc68030__) || defined(__mc68040__)
	int32_t hi, lo = a;
	__asm__("muls.l %2,%0:%1" : "=d"(hi), "+d"(lo) : "dmi"(b) : "cc");
	return static_cast<int32_t>((static_cast<uint32_t>(hi) << 16) | (static_cast<uint32_t>(lo) >> 16));
#else
	return static_cast<int32_t>((static_cast<int64_t>(a) * b) >> 16);
#endif
}
