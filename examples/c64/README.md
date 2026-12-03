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
| code + data (whole program, with `printf`) | 35 KB at `-Oz` |
| cycles per tick, mean / worst | 532,000 / 1,083,000 |
| on a PAL C64 (~985,000 cycles a second) | ~0.54 s per tick: the physics runs at about a fifth of real time |
| positions vs. the same scene run on a PC | identical, bit for bit, every tick |

For comparison, the full `hop::simulator` needs ~230 KB of 6502 code for the code this
scene executes alone, and an estimated 3–6 s per tick.

## Building

Get the [llvm-mos SDK](https://github.com/llvm-mos/llvm-mos-sdk/releases) and put its
`bin/` on `PATH` (or set `LLVM_MOS` to the SDK directory), then:

```bash
./build.sh
```

That builds `bench_6502.cpp` for the simulator and for the host, runs both, and checks
they agree. `./build.sh check` tests the assembly multiply against its C twin on the
simulator.

## Files

- `bounce_scene.h` — the room and its bodies as a `hop::lite` world. The tests in
  `tests/test_lite.cpp` run the same scene.
- `bench_6502.cpp` — runs the scene, printing cycles and a position hash per tick.
- `fast_mul12.h`, `fast_mul12_6502.s` — the `fixed12` multiply for the 6502. llvm-mos
  multiplies through a general 64-bit routine (~5,700 cycles); this one does nine 8×8
  quarter-square lookups with self-modifying operands (~700 cycles), and gives the same
  result as `fixed12`'s own multiply, rounding included. `fixed12` calls it through
  `HOP_FIXED12_MUL_RAW`. A C version of the same algorithm (~2,400 cycles) is the
  reference for testing it, and is in the main test suite.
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
