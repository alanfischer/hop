// The fixed12 suite with a platform multiply plugged in through HOP_FIXED12_MUL_RAW:
// the C64 example's table multiply (whose 6502 assembly twin build.sh checks on the
// simulator). Every result must be what fixed12's own multiply gives.
#include "../examples/c64/fast_fixed12.h"
#define HOP_FIXED12_MUL_RAW fast_mul12_c
#include "test_fixed12.cpp"
