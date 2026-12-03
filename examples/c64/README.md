# hop on the Commodore 64

`demo_bounce`'s room, simulated on a 6502 with [`hop::lite`](../../include/hop/lite.h) in
[`fixed12`](../../include/hop/fixed12.h), built with the [llvm-mos](https://llvm-mos.org)
C++ compiler. So far this directory holds the physics and the tools to measure it on the
llvm-mos 6502 simulator; the C64 renderer comes next.

## Where it stands

Measured with `./build.sh` on llvm-mos's cycle-counting 6502 simulator, 100 ticks of
100 ms:

| | |
|---|---|
| code + data (whole program, with `printf`) | 37 KB at `-Oz` |
| cycles per tick, mean / worst | 267,000 / 631,000 |
| on a PAL C64 (~985,000 cycles a second) | ~0.27 s per tick: the physics runs at a bit over a third of real time |
| positions vs. the same scene run on a PC | identical, bit for bit, every tick |

The first version took 532,000 cycles a tick. What halved it, found with
`mos-sim --profile` (cycles per instruction address, mapped to functions and to the
`lite.h` lines they were inlined from):

| change | mean cycles a tick |
|---|---|
| starting point: fixed12 multiply in assembly, the rest from llvm-mos | 532,000 |
| 32-bit square root, broadphase against cached extents, kick skips statics and zeros | 410,000 |
| divides turned into multiplies by reciprocals and precomputed mass shares (17.5 → 9 a tick) | 369,000 |
| multiply returns early on a zero operand; a slack rope needs no square root | 345,000 |
| bounds kept up to date as bodies move; indices declared within capacity | 329,000 |
| shared products in the edge/corner solve, precomputed g·dt (275 → 192 multiplies) | 318,000 |
| divide and square root in assembly | 277,000 |
| multiply's final shift by nibble tables; one bounds refresh per sweep | 267,000 |

`-O2` makes it another 6% faster for 6.6 KB more code.

For comparison, the full `hop::simulator` needs ~230 KB of 6502 code for the code this
scene executes alone, and an estimated 3–6 s per tick.

## Building

Get the [llvm-mos SDK](https://github.com/llvm-mos/llvm-mos-sdk/releases) and put its
`bin/` on `PATH` (or set `LLVM_MOS` to the SDK directory), then:

```bash
./build.sh
```

That builds `bench_6502.cpp` for the simulator and for the host, runs both, and checks
they agree. `./build.sh check` tests the assembly arithmetic on the simulator: the
multiply against its C twin, the divide and square root against hop's own code.

## Files

- `bounce_scene.h` — the room and its bodies as a `hop::lite` world. The tests in
  `tests/test_lite.cpp` run the same scene.
- `bench_6502.cpp` — runs the scene, printing cycles and a position hash per tick.
- `fast_fixed12.h`, `fast_fixed12_6502.s` — `fixed12` arithmetic in 6502 assembly,
  plugged in through `fixed12`'s `HOP_FIXED12_MUL_RAW`, `_DIV_RAW` and `_SQRT_RAW`
  hooks, each giving the same bits as hop's own code:
  - multiply: nine 8×8 quarter-square lookups with self-modifying operands, ~660
    cycles (llvm-mos's general 64-bit multiply: ~5,700). Its C twin (~2,400) is the
    reference, checked against `fixed12` in the main test suite.
  - divide: restoring division skipping leading zero bytes, ~3,100 (llvm-mos: ~5,300).
  - square root: digit by digit, ~2,600 (hop's C version on the 6502: ~5,300).
- `compat/cmath` — the llvm-mos SDK has no `<cmath>`; hop only needs the declarations.

## How the scene differs from the full demo

`hop::lite` has no rotation and one collider shape, a rounded box (see its header). So:

- nothing tumbles;
- the octahedron collides as a sphere reaching its vertices: exact against the walls,
  slightly fat against other bodies (it will still be drawn as an octahedron);
- ropes are hard length limits rather than stiff springs;
- the trigger pad is an overlap test, as before.

## Why C++ is slow on a 6502, and what helps

Code like hop's full simulator (structs reached through pointers, 32-bit math inlined
everywhere) spends most of its 6502 time moving four-byte values between memory and the
compiler's zero-page registers. `hop::lite` is written the way the 6502 wants: bodies in
a structure of arrays indexed by `uint8_t`, fixed capacity, no heap. On a small
integration loop that cut the time outside the multiplies from ~2,200 cycles per body to
~360 (hand-written assembly would be ~100).
