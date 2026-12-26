# hop on the Commodore 64

`demo_bounce`'s room, simulated on a 6502 with [`hop::lite`](../../include/hop/lite.h) in
[`fixed8`](../../include/hop/fixed8.h) (or [`fixed12`](../../include/hop/fixed12.h)), built with the [llvm-mos](https://llvm-mos.org)
C++ compiler, and drawn as a wireframe in the C64's hi-res bitmap: `./build.sh c64`
makes `bounce.prg`. It runs on VICE (not yet tried on a real C64), and every build is
checked on `emu6502.py`, a small 6502 and C64 emulator written for it (see Building).

## The demo

![bounce_c64 — demo_bounce's room in fixed8 on the C64 (as emu6502.py runs it), a wireframe in the hi-res bitmap with the moving bodies as sprites](bounce_c64.gif)

The physics runs in `fixed8`, ticks of 150 ms. Each tick is shown as four frames,
the last the tick itself and the others evenly between it and the one before,
alternating between two bitmaps so nothing is seen half drawn. Every moving body is a
sprite, so a frame draws only 4 lines (the springs and ropes), and a sprite turns
yellow while its body touches the trigger pad, as the full demo tints its bodies
(including a body that bounces on the floor through the pad between two ticks).
Measured with `./build.sh render` on the simulator:

| per 150 ms tick | cycles |
|---|---|
| physics, the trigger pad included | 137,000 |
| projecting the 7 moving bodies, and the steps between ticks | 51,000 |
| per frame: the line list (4 lines) | 1,600 |
| per frame: erasing the last frame in this buffer | 7,000 |
| per frame: drawing (~145 pixels) | 7,000 |
| per frame: the 8 sprites (placed, and new pixels copied when a size changes) | 2,500 |
| **total, four frames** | **261,000**: 15.1 frames a second, the scene moving at 57% of real time |

On the C64 the frames come at a steady beat instead: one every 4 screen refreshes
(`C64_REFRESHES_PER_FRAME` in `c64_start.s`), 12.5 frames a second, the scene at 47%
of real time. Shown as soon as each was drawn, a tick's four frames came on four
refreshes in a row (the scene at twice real time) and then the last held for ten
while the next tick ran. Now the physics runs ahead and queues its frames, and the
raster interrupt draws and shows them on the beat (see below). At every 3 refreshes
the four frames and their tick don't fit.

The frames a tick and the tick's length are build settings (`FRAMES_PER_TICK`,
`TICK_MILLI` in `render.h`; `fixed8` is stable for minutes at 150 ms and less, not
at 200). A frame costs ~19,000 cycles, a tick ~188,000 before its frames:

| frames a tick | 150 ms ticks | 100 ms ticks |
|---|---|---|
| 2 | 8.8 frames a second, 66% of real time | 9.4, 47% |
| 3 | 11.8, 59% | 12.7, 42% |
| 4 | 15.1, 57% | 16.1, 40% |
| 6 | 19.5, 49% | 20.7, 35% |

Before the box was a sprite too (it was drawn as 12 lines, and the picture filled the
viewport): 10.8 frames a second at 41%, four frames a tick. Before that, in `fixed12`
at 200 ms ticks (still there with `-DBOUNCE_FIXED12`): 7.3 frames a second at 37%; with two frames a tick and the three
spheres alone as sprites, 56 lines a frame, 3.7 at 37%; with every body drawn as
lines, 92 lines, 3.3 at 33%. Two things were tried and dropped: caching the box's scaled outline between
frames (its size changes too often for the cache to pay), and interpolating each
frame with a multiply per byte (a library call on the 6502: 11,000 cycles a frame;
now the steps are worked out once a tick, and a frame adds them).

The simulator has no screen to wait for. On the C64, `main` works out each frame
whole (its lines, the sprites' pixels that change, its sprite registers, its
buffer's bank) and queues it, up to 14 frames ahead: three and a half ticks, to ride
out runs of slow ones. The raster interrupt (`c64_start.s`), in the bottom border,
shows the frame it drew last once 4 refreshes have passed since the one before, then
draws the next queued frame into the buffer off the screen: the lines of the frame
two before it in the queue (the one that buffer shows) XORed again to erase them, its
own XORed in, the changed sprites copied. On `emu6502.py` every frame is shown exactly
4 refreshes after the last, on raster line 255; a drawing interrupt takes 16,300
cycles on average and up to 22,100, a little over a refresh, which only delays the
next refresh's interrupt, one with nothing to do. The queue stays nearly full, so the
VIC's bad lines (about 5% of the cycles in bitmap mode, which neither emulator
counts) leave room to spare. The interrupt is assembly because one in C costs the
whole program its static stack: llvm-mos can't tell what an interrupt calling
assembly might re-enter, so every function moves to the soft stack (4 KB more code
here). For the same reason the queue sits in a named section: LTO would otherwise
give it the zero page that `main`'s stack frame uses.

The line drawer was rewritten once, from 64,500 cycles a frame to 50,500, found with
`mos-sim --profile`: of its time, 35% went on setting up each line (244 cycles a
line, for lines ~9 pixels long) and the rest on ~41 cycles a pixel. Its loops are now
unrolled, by bit along x and by row along y, so they test where they are only at a
cell's edge, and keep the carry set so the error's step needs no `sec`: 29 cycles a
pixel along x, 32 along y. Each line's setup goes straight to its loop by the signs of
dx and dy. Preparing each line once for both its drawing and its erasing was worked
out and dropped: preparing costs about what setting up does.

How it's drawn (`render.h`):

- The camera is fixed, so the room and the trigger pad are drawn into both bitmaps once,
  and so is the number type's name at the top left (`fixed8`, as the other demos show
  theirs): its letters copied from the C64's own character ROM (the lower-case set),
  banked in for the moment it takes. The host preview, which has no ROM, has those
  glyphs' bytes in `render.h`, and `emu6502.py` answers the program's ROM reads with
  them.
- Lite bodies only translate, so each body's outline is a constant 2D shape that only
  changes size with depth: an 8×8-bit scale per vertex, after projecting one point per
  body (a few multiplies, and a table lookup for the divide by depth).
  `gen_render_tables.py` works out the camera, the outlines and the room's lines in
  floating point once.
- Lines are XORed into the bitmap, so drawing a frame's list again erases it and leaves
  the room underneath intact. A line leaves out its first pixel, and every outline's
  corners end an odd number of edges, so outlines don't cancel themselves at corners.
- The octahedron is drawn turned 70° about z: square-on, one corner falls on another
  edge from this camera, which cancelled when it was drawn as XORed lines. (It
  collides as a sphere, so its drawn orientation is free.)
- Every moving body is drawn with the VIC's eight sprites: they cost no drawing or
  erasing, and the lines to them (springs, ropes) still are lines. A doubled sprite
  is at most 48×42 screen pixels, so the room is drawn at 90% of the size that
  would fill the viewport (`IMAGE_SCALE` in `gen_render_tables.py`): at full size the
  leash and the box each needed two.
  - The three spheres (sprites 0-2) are circles. A sprite is 24×21 pixels, so a
    circle of radius up to 10 is drawn at full resolution; past that it would be
    drawn at half the radius in a sprite doubled both ways, which no sphere can need
    at 90% (the partner, at its nearest to the camera, is 10). The 11 circles are
    drawn once at startup.
  - The octahedron (3) is its silhouette, the pendulum (4-5) its outline over two
    sprites (it is too tall for one), the leash (6) and the box (7) their outlines.
    `gen_render_tables.py` draws them into doubled sprites (a pixel 2×2) at 8 sizes,
    one for each 16 steps of the outline scale, so they change size in steps of ~6%.
    A size need only fit the sprite if its body can get that near the camera: the
    generator works out how near each can get, from the walls and, for the leash, its
    3 m rope (a hard limit in lite). The box fits wherever it goes; the leash fits up
    to scale 190, the largest seen in 20 minutes of running, and could reach 220 at
    the end of its rope nearest the camera: there it would be drawn up to 12% small.
  - A sprite is given new pixels, a 63-byte copy, only when its body's size changes.
    The VIC reads sprites from the bank it shows, so each buffer has its own eight:
    three in the room after its bitmap, five at `$8400` (bank 2) or in bss (bank 3).
    The raster interrupt copies new pixels into a buffer as it draws it, and moves
    the sprites and sets their colours as it shows it.
- The trigger pad: its sprites are yellow while their body touched it in the tick,
  light blue otherwise; the frames between two ticks take the nearer tick's. lite
  says which: `simulator::touched`, the pad tested wherever a body's motion stopped in the
  tick (each impact, and where it ended up). At 150 ms ticks most bounces on the pad
  are in the floor and out again within a tick, so testing only where each tick ends
  missed most of them: 20 frames of the GIF's 320 lit, now 60. It costs ~4,500 cycles
  a tick: the broadphase (in assembly) says when a body's path meets the pad's bounds,
  and only then does lite run the exact test (`simulator::overlaps`).

Memory, with the two bitmaps (`c64.ld`):

| | |
|---|---|
| `$0200–$07FF` | the sprites' circles (filled at startup), the compiler's static stack |
| `$0801–$7FC7`, `$8540–$9662` | the program (34 KB with llvm-mos SDK v22.0.0, `main` first; the rest spills past screen B, 2,461 bytes short of bitmap B) |
| `$8400–$853F` | bitmap B's sprites 3-7 (the VIC sees the character ROM at `$9000`, not RAM) |
| `$8000`, `$A000` | screen B (colours) and bitmap B, VIC bank 2; bitmap B's sprites at `$BF40` |
| `$C000`, `$E000` | bitmap A (under the I/O registers) and screen A, VIC bank 3; bitmap A's sprites at `$DF40` |
| `$E400–$FFF9` | the multiply's tables (filled at startup), bss (with bitmap A's sprites 3-7), the soft stack |

The scene isn't built on the C64: building it is ~6 KB of code that runs once.
`gen_scene_image.cpp` builds it on the simulator, with the same compiler and flags,
and writes its bytes (711 of them in `fixed8`: the non-zero runs) for the program to copy in.

The program runs with all 64 KB as RAM (`$01 = $34`) and maps the I/O registers in only
to touch them. Bitmap A sits under them, and the RAM under the KERNAL holds data, so
`c64_start.s` maps the ROMs out at the start of `main`, turns the CIAs' interrupts
off, and points the IRQ vector, now in RAM, at its raster interrupt. That
has to wait for `main`: the C runtime's own startup calls the KERNAL (to pick the
character set). The first version mapped the ROMs out in an earlier startup hook, and
`emu6502.py` caught the program jumping into RAM where the KERNAL had been.

## The physics

Measured with `./build.sh` on llvm-mos's cycle-counting 6502 simulator (SDK v22.0.0),
50 ticks of 150 ms in `fixed8` (the C64's step: hop's swept collision takes big ones):

| | |
|---|---|
| code + data (whole program, with `printf`) | 32 KB at `-O2` |
| cycles per tick, mean / worst | 135,000 / 315,000 |
| cycles per simulated second | 809,000: the physics runs at 121% of real time on a PAL C64 (~985,000 cycles a second) |
| positions vs. the same scene run on a PC | identical, bit for bit, every tick |

`fixed8` ([`hop::fixed8`](../../include/hop/fixed8.h)) is Q8.8 in 16 bits: ±128 m at
3.9 mm, ample for a 6 m room, and every value half the bytes of `fixed12`'s to move,
add and compare. Its multiply (`fast_fixed8_6502.s`) is at most four 8×8 products
and keeps only 16 bits; lite's broadphase, kick and bounds refresh have `fixed8`
versions too (`fast_lite8_6502.s`). Against `fixed12` at 200 ms (`-Oz`, as before):
1.57 million cycles per simulated second; `fixed8` at 150 ms in plain C (llvm-mos's
32-bit multiply): 2.81 million; with its arithmetic in assembly: 1.07 million; with
lite's steps too: 0.86 million; at `-O2`: 0.83 million. The price: `fixed8` needs
steps of 150 ms or less to stay stable for minutes (at 200 ms the scene ran away
after ~200 s), and its edge sweep scales a short move up by at most 2^6, not 2^10.

The history below is `fixed12`'s, at 200 ms ticks. The first version took 532,000
cycles a tick. What halved it, found with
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
| lite split into separate steps (the compiler handles the pieces less well) | 289,000 |
| broadphase in assembly | 262,000 |
| kick and bounds refresh in assembly | 251,000 |

Then the step went from 100 ms to 200 ms (cycles per simulated second, 100 ms ticks
first): 2.51M, and 1.97M at 200 ms, once a slow contact pressed by a large step's
acceleration settles instead of bouncing (without that the scene blew up past
100 ms). Then, at 200 ms:

| change | cycles per simulated second |
|---|---|
| 200 ms ticks | 1,970,000 |
| divide and square root a byte of radicand or dividend at a time | 1,849,000 |
| the narrowphase sweeps arrays directly, without copying vectors or returning a hit | 1,835,000 |
| multiply takes four products, not nine, when both operands are under 16 in magnitude (99% of them) | 1,748,000 |
| `memcpy` and `memset` in assembly, fast for under 129 bytes (`mem_6502.s`) | 1,625,000 |
| `fixed12` left unset by its default constructor, like `float`; a sweep's two hits made once a body, not once a candidate | 1,574,000 |

The compiler zeroes and copies small arrays and vectors by calling `memset` and
`memcpy`, from the sweeps: ~66 and ~22 times a tick. The SDK's take ~35 cycles a
byte; they came to 10% of the physics' cycles. Their replacements take 11 and 16
cycles a byte. Most of the zeroing wasn't needed at all: `fixed12` (and `fixed16`,
`fixed32`) zeroed itself when default-constructed, so every scratch array (`T n[3]`)
was cleared before being written. Now `T x;` is unset and `T x {}` zero, as for
`float`, which hop's code already had to allow for. On a PC this changes nothing
measurable: `hop_bench` in `float` and `fixed16` moves within its noise, ±4%. (A
swap of the two hits by index, rather than copying the best, was tried and dropped:
llvm-mos reaches every field through a pointer then, 3% slower and 1.3 KB bigger.)

`-O2` made `fixed12` 65% of real time for 6.4 KB more code, which the C64 couldn't spare then; `fixed8`'s smaller code leaves room for it. A narrowphase in assembly was tried and dropped: the inlined C is cheaper
than it looked in a profile with every step forced out of line, and the assembly
version came out slower. So was the bounce response (`respond`), written in assembly
from a generator like `fast_lite_6502.s`'s and bit-exact: 313,000 cycles a tick
against 314,000. Its ~20 multiplies are already assembly, and what the C spends
around them (3,500 cycles a call, ~5 calls a tick) is mostly moving 4-byte operands
in and out of the multiply, which the assembly paid as well (3,200). The rest of the
compiled C in the sweeps is the same kind of glue, spread over six steps at 14,000 to
20,000 cycles a tick each: what's left to gain by hand is a few percent, not a
multiple.

For comparison, the full `hop::simulator` needs ~230 KB of 6502 code for the code this
scene executes alone, and an estimated 3–6 s per tick.

## Building

Get the [llvm-mos SDK v22.0.0](https://github.com/llvm-mos/llvm-mos-sdk/releases/tag/v22.0.0)
and put its `bin/` on `PATH` (or set `LLVM_MOS` to the SDK directory). Later releases
(v22.1.0 through v23.5.0, the newest in December 2026) make each C++ function about 10%
bigger, as their compiler saves more of its zero-page registers around calls, and the
physics about 5% slower (141,800 cycles a tick). With them `bounce.prg` doesn't fit at
`-O2`, so `./build.sh c64` builds it at `-Os` and says so, and `./build.sh render`
doesn't fit the simulator's memory. Then:

```bash
./build.sh
```

That builds `bench_6502.cpp` for the simulator and for the host, runs both, and checks
they agree. `./build.sh check` tests the assembly arithmetic on the simulator: the
multiply against its C twin, the divide and square root against hop's own code (twice:
the second time with the multiply's tables filled at startup, as on the C64); `fixed8`'s
multiply, divide and square root against hop's own; and `memcpy` and `memset` against
byte loops.

```bash
./build.sh render
```

checks the renderer's assembly against its C++ on the simulator (random lines and
outlines), then runs the C64's frame loop there, printing cycles, and compares every
frame with the same loop run on the host.

```bash
./build.sh c64
```

builds `bounce.prg` (load it with `LOAD "BOUNCE.PRG",8` and `RUN`, or drop it on VICE),
then runs it on `emu6502.py` until it has flipped buffers 150 times (past several
frames with a body on the trigger pad) and checks that each frame shown is the host
preview's, bit for bit, sprites and their colours included; it prints the cycles
between the frames shown (78,623 at a frame every 4 refreshes; 79,155 at `-Os` with SDK v23.5.0). To watch it without a C64:

```bash
c++ -std=c++17 -O2 -I../../include render_preview.cpp -o render_preview
./render_preview frames.bin 80 && python3 preview.py frames.bin bounce_c64.gif 80
```

(80 ms a frame is the C64's pace, a frame every 4 refreshes; `preview.py` needs
Pillow.)

## Files

- `bounce_scene.h` — the room and its bodies as a `hop::lite` simulator: the scene the web
  playground runs (`../bounce_room.h`), the trigger pad included; and the demo's
  number type and step (`fixed8` at 150 ms; `-DBOUNCE_FIXED12`: `fixed12` at 200 ms).
  The tests in `tests/test_lite.cpp` run the same scene.
- `bench_6502.cpp` — runs the scene, printing cycles and a position hash per tick.
- `fast_fixed12.h`, `fast_fixed12_6502.s` — `fixed12` arithmetic in 6502 assembly,
  plugged in through `fixed12`'s `HOP_FIXED12_MUL_RAW`, `_DIV_RAW` and `_SQRT_RAW`
  hooks, each giving the same bits as hop's own code:
  - multiply: 8×8 quarter-square lookups with self-modifying operands, four of them
    when both magnitudes are under 2^16 and nine otherwise, ~610 cycles (llvm-mos's general 64-bit multiply: ~5,700). Its C twin (~2,400) is the
    reference, checked against `fixed12` in the main test suite.
  - multiply also returns at once for an operand of 0 or exactly ±1.
  - divide: restoring division a dividend byte at a time, ~2,000 (llvm-mos: ~5,300).
  - square root: digit by digit a radicand byte at a time, keeping 2·root so each
    step's trial is a subtract with the carry clear, ~1,800 (hop's C version on the
    6502: ~5,300).
- `fast_fixed8.h`, `fast_fixed8_6502.s` — `fixed8` arithmetic in 6502 assembly, through
  its `HOP_FIXED8_*` hooks, the same bits as hop's own: multiply (at most four 8×8
  products, ~400 cycles), divide (~1,100: a quotient that fits 16 bits skips the first
  8 of 24 steps) and square root (~1,500).
  `test_fast_fixed8_6502.cpp` checks them on the simulator against hop's C++.
- `fast_lite.h`, `fast_lite_6502.s`, `fast_lite8_6502.s` — `hop::lite`'s broadphase
  (which also says when a trigger is near), kick and bounds refresh in 6502 assembly, for `fixed12` and `fixed8` simulators, plugged
  in through lite's `HOP_LITE_*` and `HOP_LITE_*8` hooks, giving the same results as
  its C++. They address the simulator's arrays with absolute indexed loads
  (`lda px+1,y`), whose operands `fast_lite_bind` patches with the arrays' addresses
  when the simulator updates. Both `.s` files are generated by `gen_fast_lite.py`, which turns
  `{px+1}`-style placeholders into patch sites and writes the table `fast_lite_bind`
  walks; edit the templates there and rerun it.
- `compat/cmath` — the llvm-mos SDK has no `<cmath>`; hop only needs the declarations.
- `mem_6502.s` — `memcpy` and `memset` in assembly, in place of the SDK's (which are
  weak symbols); `test_mem_6502.cpp` checks them against byte loops.
- `bounce_c64.cpp`, `c64.ld`, `c64_start.s` — the C64 program, its memory map, and the
  routine that takes the machine over from the KERNAL, with the raster interrupt that
  draws the queued frames and shows them on the beat.
- `gen_scene_image.cpp`, `scene_image_load.h` — builds the scene on the simulator, as
  bytes for the programs, and loads them.
- `render.h` — the renderer's portable part: projection, outlines, line lists, the
  sprites' circles and places, and the reference line drawer. `render_tables.h` is written by `gen_render_tables.py`.
- `draw_6502.s` — the line drawer (Bresenham, XOR, an unrolled loop for each of the four
  octant pairs) and the outline placement, in assembly; the same pixels as `render.h`.
- `render_6502.cpp` — the frame loop on the simulator or the host, for `./build.sh render`.
- `render_preview.cpp`, `preview.py` — the frame loop on the host, as C64 bitmaps and
  sprites; and those as a GIF or PNG.
- `emu6502.py` — a small 6502 with just enough C64 (memory banking, a raster counter
  and interrupt, the VIC's bank, bitmap and sprites, and the character ROM's bytes for
  the label) to run `bounce.prg`; it also runs mos-sim images, and
  reproduces mos-sim's output on the physics benchmark.

## How the scene differs from the full demo

`hop::lite` has no rotation and one collider shape, a rounded box (see its header). So:

- nothing tumbles;
- the octahedron collides as a sphere reaching its vertices: exact against the walls,
  slightly fat against other bodies (it will still be drawn as an octahedron);
- ropes are hard length limits rather than stiff springs;
- the trigger pad is an overlap test, as before, made wherever a body stops in a tick,
  and the bodies it tints are yellow.

## Why C++ is slow on a 6502, and what helps

Code like hop's full simulator (structs reached through pointers, 32-bit math inlined
everywhere) spends most of its 6502 time moving four-byte values between memory and the
compiler's zero-page registers. `hop::lite` is written the way the 6502 wants: bodies in
a structure of arrays indexed by `uint8_t`, fixed capacity, no heap. On a small
integration loop that cut the time outside the multiplies from ~2,200 cycles per body to
~360 (hand-written assembly would be ~100).
