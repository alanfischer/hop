#pragma once

// Fast fixed8 arithmetic for the 6502, plugged into hop::fixed8 through its
// HOP_FIXED8_MUL_RAW / _DIV_RAW / _SQRT_RAW hooks (build.sh shows the flags):
// fast_fixed8_6502.s, which uses fast_fixed12_6502.s's quarter-square tables. Each
// gives the same bits as fixed8's own C++; test_fast_fixed8_6502.cpp checks them
// against it on the simulator. Include this header first.
#include <stdint.h>

#if defined(__mos__)
extern "C" int16_t fast_mul8_6502(int16_t a, int16_t b);
extern "C" int16_t fast_div8_6502(int16_t a, int16_t b);
extern "C" int16_t fast_sqrt8_6502(int16_t raw);
inline int16_t fast_mul8(int16_t a, int16_t b) { return fast_mul8_6502(a, b); }
inline int16_t fast_div8(int16_t a, int16_t b) { return fast_div8_6502(a, b); }
inline int16_t fast_sqrt8(int16_t raw) { return fast_sqrt8_6502(raw); }
#endif
