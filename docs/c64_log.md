# hop on a Commodore 64: a log

How hop's bounce demo went from "could this run on a C64?" to a 38 KB 6502 program
that shows the room at 15 frames a second, moving at 57% of real time, bit-identical
to the same code on a PC. Every number here was measured on llvm-mos's cycle-counting 6502 simulator
(`mos-sim`), or with host-side instrumentation; where something was estimated, it says
so. The wrong turns are kept in, because they were the instructive part.

## 1. The question, and the first numbers

The demo (`examples/demo_bounce.cpp`) bounces a box, two capsules, an octahedron and
three spheres around a 6 m room, with springs, ropes and a trigger pad. The C64 has a
~1 MHz 6502 (985,248 cycles a second on PAL; about 18,500 usable per 50 Hz frame) and
64 KB of RAM. The tool was [llvm-mos](https://llvm-mos.org), a clang/LLVM port to the
6502 that compiles C++17, and whose simulator counts cycles.

What does hop's arithmetic cost on a 6502? Cycles per operation, llvm-mos:

| | cycles |
|---|---|
| 32-bit add | 53 |
| `fixed16` multiply (through a 64-bit product) | 2,554 |
| `fixed16` divide | 6,015 |
| `fixed16` square root (hop's Newton, 3 steps) | 24,009 |
| soft-float add / multiply / divide | 410 / 785 / 2,023 |

The first surprise: hop's fixed point was *slower* than soft float, because its multiply
goes through llvm-mos's general 64-bit routine.

How much arithmetic does a tick need? A host build of the scene with a counting
`fixed16` said: 29,298 multiplies per tick on average, 322,613 in the worst tick. With
rotation turned off, 1,882, fifteen times fewer; the spinning octahedron was the
single most expensive body. The seven trigger-pad probes alone cost ~17,000 multiplies
a tick, where a point-in-box test would do. At 2,554 cycles a multiply, the average
tick came to about 76 seconds on a C64.

Two portability bugs turned up on day one: `int` is 16 bits on the 6502, so
`fixed16`'s `1 << bits` overflowed; and `fixed32` needs `__int128`, which the 6502
target doesn't have.

## 2. Smaller fixed point: fixed8 or fixed12?

A host-side `fixedq<W, F>` emulated any W-bit format with F fraction bits, wrapping
exactly as W-bit hardware would and counting every overflow. The bounce scene, 24
simulated seconds per format:

| format | storage | without rotation | with rotation |
|---|---|---|---|
| Q16.16 (`fixed16`) | 32 bits | fine | fine |
| Q12.12 | 24 bits | fine | fine |
| Q16.8 | 24 bits | fine | blew up: bodies left the room, energy 263 → 3,167 |
| Q8.8 | 16 bits | zero multiply overflows | 53,000 multiply overflows |
| Q6.10, Q4.12 | 16 bits | thousands of overflows | worse |

Rotation needs fraction bits, not range. Q12.12 handled everything, and 24 bits is as
natural on a 6502 as 32.

But lower precision made the scene do *three times* the multiplies, which made no
sense. Tracing it tick by tick found the octahedron hitting the floor at 5.9 m/s and
then sitting perfectly still with its velocity pointing up. `trace_convex_solid`
treats a point within `epsilon·½` of a face as inside it; with a 1-raw-unit epsilon
that half rounds to **zero**, so a body exactly touching the floor read as overlapping
it, every sweep returned "hit at time 0", and it could never leave. `fixed16` is immune
only because its epsilon is 16 raw units. Fix: an epsilon of at least 2 raw units.

The other cause: truncating multiplies bias every `v·dt` toward −∞, and a perfectly
elastic ball lost 0.5% of its height per bounce in Q12.12, 5% in Q8.8. Round-to-nearest
fixed Q12.12 exactly. Q8.8 with rounding instead *gained* energy and let the octahedron
sink into the floor: its 1/√3 face normals are too coarse at 8 fraction bits. Q8.8 was
dropped. (It came back for `hop::lite`, which has neither rotation nor those normals:
section 13.)

A small C++ trap cost an hour here: `const bool rnd = !std::is_constant_evaluated() &&
flag;` is always false. Initializing a `const bool` is itself a manifestly
constant-evaluated context, so `is_constant_evaluated()` returns true there.

## 3. "How fast will it run?"

To measure the real thing, all of hop had to compile for the 6502. The llvm-mos SDK
ships no `<vector>`, `<memory>`, `<functional>`, `<variant>`, `<unordered_map>` or
`<cmath>`, so a few hundred lines of minimal replacements went into a scratch
directory. (The SDK's `<type_traits>` declares `std::swap` but never defines it.)
Then all of hop compiled.

It also turned out to be about **600 KB** of 6502 code at `-Os` and 330 KB at `-Oz`,
against 64 KB of RAM.

To see how much of that the scene actually needs, the host recorded every function the
bounce scene enters (`-finstrument-functions`), and the 6502 link replaced every
function it never entered with a three-instruction stub that aborts if called. That
works because hop's functions are templates or inline, so weak, and a strong stub
overrides them even under link-time optimization. Result: the code the scene
*executes* is ~265 KB. (At `-Os` that stubbed build crashed llvm-mos's code generator,
"Scavenger spill for register not yet implemented": the stubs changed what got inlined.
`-Oz` compiled.) Turning GJK off brought it to ~230 KB, at the price of 15% more
multiplies.

Even February's original translation-only hop (a 1,200-line simulator, three shapes)
is ~83 KB at `-Oz`. The disassembly showed why C++ is so big on a 6502: the most
common instructions by far are loads and stores shuffling four-byte values between
memory and llvm-mos's zero-page "registers", and computing struct field addresses.
There are only ~2,900 subroutine calls in the whole thing; everything is inlined.

The individual collision routines that did fit could be timed. One octahedron-versus-
floor test took 12.8 million cycles the first time (one-time initialization of hop's
constants) and 2.2 million after that: two seconds of C64 time for one pair. The
earlier "about a tick a second" estimate was revised to three to six seconds a tick,
even with hand-written arithmetic.

## 4. Why C++ is slow there, and what helps

The same work (advance eight bodies one step) written three ways, with a fixed-cost
stand-in multiply so only the surrounding code is compared:

| style | cycles per body besides multiplies |
|---|---|
| hop style: array of structs, `vec3` by reference, 32-bit | ~2,190 |
| structure of arrays, `uint8_t` index, globals, 32-bit | ~360 |
| the same with 24-bit values | ~244 |
| hand-written assembly (estimate) | ~100 |

Written the way the 6502 wants, C++ lands within 2–3× of assembly; hop's style is
about 20× off. (A first version of this comparison gave nonsense: llvm-mos's generic
multiply is a shift-and-add loop whose time depends on the operands, so subtracting
an average multiply cost didn't work.)

## 5. hop::lite

So instead of trimming hop, a separate small simulator, `include/hop/lite.h`, written
for the 6502 from the start: fixed capacity, a structure of arrays indexed by
`uint8_t`, no heap, templated on the scalar type so it also runs in `double` on a PC.

The design rests on one observation. If every collider is a *rounded axis-aligned box*
(a box core grown by a radius: sphere, box and axis-aligned capsule are all special
cases), then without rotation the Minkowski sum of any two is another rounded box,
cores and radii adding. So every pair test is the same exact routine: sweep a point
against a rounded box, faces by a slab test, edges and corners by cylinder and sphere
solves. The octahedron collides as a sphere reaching its vertices, which is exact
against the walls.

It was checked against a brute-force march on 20,000 random cases, which found two
bugs:

- The solve scales short moves up by 2^k to keep precision when squaring them in fixed
  point. The time then has to be multiplied back by 2^k, not divided.
- A "missing" debug print: `printf` output was buffered and lost when `assert`
  aborted. `stdbuf -o0` showed the real failure.

`fixed12` went into hop properly along the way. Its tests turned up a pre-existing
`fixed16` issue: its cosine polynomial is off by up to 0.009 near ±90°, against
0.0003 for its sine, so `fixed12` takes cosine as sin(x + π/2).

## 6. Making it physically honest

The first full scene runs found energy coming from nowhere. In order:

1. **An elastic ball gained height every bounce.** Gravity was added for the whole
   tick before the sweep, so a bounce mid-tick reflected gravity it hadn't yet
   accumulated. Fix: leapfrog integration (half a kick, the sweep, half a kick).
2. **Bounces then came out randomly ±13% high or low at 100 ms ticks.** Leapfrog's
   velocity at impact is the mid-tick one; the error is exactly (½ − τ)·dt·(1+e)·(g·n)
   for a bounce at fraction τ of the tick, so it can be added back. Afterwards a
   dropped ball returns to exactly 2.000 m, at 16 ms and at 100 ms.
3. **The scene's energy exploded at 100 ms** (276 → 171,000). One link at a time
   pinned it on the stiff ropes. A rope is a stiff spring in hop; snapping taut while
   its ball bounced off a wall, it pumped energy in. Ropes became hard length limits.
4. **The bounce correction made linked scenes worse,** because a spring's acceleration
   is stale by the time of impact. It now corrects for gravity only, which is constant
   and so exact.
5. **Energy still doubled in ten minutes at 100 ms, even with no links at all.**
   Pushing two overlapping moving bodies apart by position, with no velocity to pay for
   it, was the pump. Overlaps between moving bodies are now resolved through velocity
   alone.
6. **Brief stalls:** body A, touching body B, couldn't move because B hadn't moved yet
   this tick. Letting A through when the two are separating fixed the stalls, but then
   a box sank 16 cm into the floor: once B *has* moved, A must not follow it in. The
   rule applies only when B moves later in the tick.

After that the scene runs ten minutes at 16, 50 and 100 ms steps, in `double` and
`fixed12`, with energy never more than 7% above its start and no body ever more than
5 mm outside the room.

## 7. Making hop build on a 6502

So the example could use hop's real headers: the 16-bit-`int` shifts in `fixed16` were
fixed, `fixed32` gained a portable fallback for compilers without `__int128` (checked
bit for bit against `__int128` on a million random pairs), `__builtin_clz` got a
16-bit-`int`-safe variant, and `scalar_traits.h` now includes the `<type_traits>` it
uses instead of relying on `<cmath>` to bring it in.

## 8. First run on the 6502, and the multiply

The scene in `hop::lite` with `fixed12`: a 41 KB program, **1,460,000 cycles per
100 ms tick**, and positions bit-identical to a PC run of the same file on all 100
ticks.

A `fixed12` multiply cost 5,720 cycles, almost the entire budget. `fixed12` gained a
hook, `HOP_FIXED12_MUL_RAW`, for a platform to supply its own:

- A table multiply in C: nine 8×8 products, each two lookups in a quarter-square table
  (a·b = ⌊(a+b)²/4⌋ − ⌊(a−b)²/4⌋), matching `fixed12` exactly on 11 million pairs,
  rounding included. 2,440 cycles; the tick dropped to 1,020,000.
- The same algorithm in 6502 assembly, the classic codebase64 trick: each multiplicand
  byte is written into the operands of `lda table,y` / `sbc table,y`, so the 6502's
  indexed addressing forms a+b and a−b for free. llvm-mos's calling convention was
  learned by compiling three probe functions and reading their disassembly (arguments
  in A, X, then zero-page `__rc2`…). 696 cycles; the tick dropped to **532,000**.


## 9. The optimization round

`mos-sim --profile` prints the cycles spent at every instruction address. Mapped
through the ELF symbol table, and through debug info to the `lite.h` line each
instruction was inlined from, it showed exactly where time went:

| change | mean cycles a tick |
|---|---|
| start | 532,000 |
| 32-bit square root, broadphase against cached extents, kick skips statics and zeros | 410,000 |
| divides turned into multiplies by reciprocals and precomputed mass shares (17.5 → 9 a tick) | 369,000 |
| multiply returns early on a zero operand; a slack rope needs no square root | 345,000 |
| bounds kept current as bodies move; indices declared within capacity | 329,000 |
| shared products in the edge/corner solve, precomputed g·dt (275 → 192 multiplies) | 318,000 |
| divide and square root in assembly | 277,000 |
| multiply's final shift by nibble tables | 267,000 |

The multiply's zero early-exit met the 6502's ±128-byte branch range: the exit stub
had to sit *before* the routine's entry point to be reachable.

The "indices declared within capacity" step is a nice one. The 6502 can read an array
element with a single indexed load only when the index fits in a byte. With `j < count`
the compiler couldn't prove `j × 4` did, so it built a 16-bit pointer for every access.
`__builtin_assume(count ≤ 16)` fixed that loop by 4%.

Dead ends, measured and dropped: storing `fixed12` natively in 24 bits (`_BitInt(24)`),
which gained nothing because converting back to 32 bits for every multiply call ate the
saving; and moving the simulator's arrays to static storage, which also gained nothing. A
mysterious 32-bit integer multiply in the profile turned out to be the benchmark's own
hash computation.

## 10. Steps in assembly, and bigger steps

Next, lite's update was split into named steps (compute accelerations, ropes, kick,
sweep, broadphase, narrowphase, push-out, respond), so the hot ones could be replaced
one by one. The split cost 8% by itself, because the compiler handles separate pieces
less well than one big inlined function. Then the steps that are pure array
traffic went to 6502 assembly through `HOP_LITE_*` hooks: broadphase, kick and bounds
refresh. They read the simulator's arrays with absolute indexed loads (`lda px+1,y`), whose
addresses are patched in when the simulator updates. A Python generator writes those 131
patch sites. That got back to 251,000 cycles per 100 ms tick.

Why assembly wins here: the compiler keeps each 32-bit value in four zero-page
registers and moves it in and out of them for every operation. Hand-written code works
straight on the arrays, a byte at a time, and skips bytes it knows are zero.

The narrowphase went to assembly too, and came out *slower* than the C++. Its C cost
had been measured in a profiling build that forced every step out of line, and that
inflated it. Measured on the normal build, the inlined C was already good. Lesson:
profile the build you ship.

The bigger win was the step size. hop's sweeps are exact, so long steps are fine for
collision; what broke at 150 ms and up was resting contact. A large step's own
acceleration pushes a resting box into the floor at a speed that looks like an impact,
so it bounced forever. Treating a contact as resting when its closing speed is no more
than twice what one step of acceleration gives fixed it, and the scene is stable up to
250 ms. At 200 ms the physics costs 1.97M cycles per simulated second, against 2.51M
at 100 ms.

Then, at 200 ms:

| change | cycles per simulated second |
|---|---|
| 200 ms ticks | 1,970,000 |
| divide and square root a byte at a time instead of a bit | 1,849,000 |
| narrowphase sweeps arrays directly, no vector copies or hit structs | 1,835,000 |
| multiply: four 8×8 products instead of nine when both operands are under 16 | 1,748,000 |

That last one came from counting operands: 99% of the simulation's multiplies have
both magnitudes below 2^16 raw (16.0 in fixed12). For those, the 24×24 product
collapses to 16×16, and its rounding and final shift get one byte shorter too.

## 11. The renderer

The plan fell out of what lite can't do. Bodies don't rotate, so each one's outline
(a box, an octahedron, a circle for a sphere, a stadium for a capsule) is a fixed 2D
shape from a fixed camera, changing only in size with depth. Per body, per tick, one
point is projected; per vertex, an 8×8-bit scale. A Python script works out the camera,
the outlines and the room's lines in floating point once.

Lines are XORed into the bitmap. Drawing a frame's list again erases it, and the room
underneath survives without being redrawn. XOR has two traps. Two lines sharing a
corner cancel at that pixel, so every line leaves out its first pixel, and the script
directs each outline's edges so that every corner ends an odd number of them. And
nearly collinear lines cancel each other along their whole length. Square-on, from
this camera, one corner of the octahedron sat on another edge, and the octahedron
dissolved into noise. It collides as a sphere, so it's now drawn turned 70° about z,
an angle the script searched for.

Every piece has a reference. The 6502 line drawer matches a C++ one pixel for pixel on
random and edge-case lines. The frame loop prints a hash per frame on the simulator,
matching the host's. A host preview runs the C64's exact double-buffered loop, checks
that each erase leaves only the room, and writes GIFs.

The first measurement: building the line list in C++ cost more than drawing it (104k
cycles a frame, an `int16` multiply per vertex coordinate). The same work in assembly,
reusing the fixed12 multiply's quarter-square routine, took 27k.

Then memory. With two 8 KB bitmaps and their colour screens, the 37 KB program doesn't
fit in one piece. The C64's linker script was rewritten:

- the program is split around screen B, with lld's non-contiguous regions;
- `main` (20 KB) goes first, or it doesn't pack;
- the multiply's tables (2.5 KB) are computed at startup into RAM under the KERNAL;
- bitmap A sits in the RAM under the I/O registers, with the CPU running all-RAM.

There's no VICE here, so a small 6502 emulator in Python checks the real binary. It
models the CPU port's banking, failing on any read from a ROM it doesn't have, plus a
raster counter and the VIC's bank and bitmap registers. Before trusting it with the
C64 binary, it reproduced mos-sim's output on the physics benchmark. Its first run
found a real bug: the C runtime's startup calls the KERNAL after the early hook had
mapped it out, which on a C64 jumps into RAM. Taking over at the top of `main` fixed
that. Since then, the frames the `.prg` shows match the host preview's bit for bit.

Where the time goes, per 200 ms tick, showing two frames (the second halfway to the
next tick): physics 326k, projection 47k, and per frame 29k for the line list, 64k to
erase and 64k to draw. That's 687k cycles: 2.9 frames a second, the scene moving at
29% of real time.

## 12. Faster frames

At 2.9 frames a second the picture, not the physics, was the bottleneck: 2 × 128k of
the 687k a tick went on erasing and drawing lines. In order:

- **The line drawer, rewritten** from a `mos-sim --profile` that said 35% of its time
  went on setting up each line (244 cycles, for lines ~9 pixels long). The pixel loops
  are now unrolled by bit along x and by row along y, so they test where they are only
  at a cell's edge, and keep the carry set so the error's step needs no `sec`. Each
  line's setup jumps straight to its loop by the signs of dx and dy. Draw and erase
  each went from 64,500 to 50,500 cycles a frame, the same pixels bit for bit.
- **Buffers switched by the raster interrupt.** The loop used to wait for the bottom
  border before each switch: 27,000 cycles a tick. Now it builds the next frame's
  lines, then hands the switch to the interrupt, and by then the last frame has been
  shown: 12 cycles a tick spent waiting, 1,300 in the interrupt. That took a third line
  list: two say what each buffer shows, the third holds the next frame.
- **`memcpy` and `memset` in assembly.** The compiler zeroes and copies small arrays and
  vectors in the sweeps by calling them, ~88 times a tick, and the SDK's take ~35 cycles
  a byte: 10% of the physics. Replacements at 11 and 16 cycles a byte took the physics
  from 349,500 to 325,000 cycles a tick.
- **Fixed point left unset by default, like `float`.** Most of that zeroing wasn't needed
  at all: `fixed12`, `fixed16` and `fixed32` zeroed themselves when default-constructed,
  so every scratch array in the sweeps was cleared before being written, a `memset` call
  each, ~40 a tick. Now `T x;` is unset and `T x {}` is zero, which hop's generic code
  already had to allow for, since it also runs in `float`. Physics 325,000 to 315,000; on
  a PC, nothing measurable.
- **Sprites.** The VIC's eight hardware sprites cost nothing to draw or erase. The three
  spheres went first, as circles drawn once at startup (92 lines a frame to 56: 3.7
  frames a second). Then the octahedron and the two capsules, drawn by the Python
  script into doubled sprites at 8 sizes and copied in only when a body changes size.
  The capsules were too long for one sprite and took two each, which used up all eight;
  the box stayed as lines (16 lines a frame). Each buffer needs its own eight, since
  the VIC reads sprites from the bank it shows. The interrupt moves them as it switches
  buffers.
- **The scene shipped built.** Building the simulator on the C64 was ~6 KB of code that ran
  once. The simulator builds it now and writes its non-zero bytes (932) for the program
  to copy in: 38,460 bytes to 35,928.
- **Several frames a tick.** Frames between two ticks are interpolated; at first that
  was a multiply per byte per frame, a library call on the 6502, 11,000 cycles a frame.
  Worked out once a tick as steps that each frame adds, it costs next to nothing. Four
  frames per 200 ms tick: 7.3 frames a second, the scene at 37% of real time.

Tried and dropped: the bounce response in assembly (bit-exact, 313,000 cycles a tick
against the C's 314,000: its multiplies were already assembly, and the glue around them
is mostly operands moving in and out, which the assembly paid too), and caching the
box's scaled outline between frames (its size changes too often for a cache to pay).

## 13. fixed8, for the frame rate

At 7.3 frames a second the physics was the bulk of a tick again: 1.57M cycles per
simulated second in `fixed12`, about 314,000 of the 539,000 a 200 ms tick cost. The
goal was a higher frame rate, so the next lever was the size of every number. Section 2
had dropped Q8.8 for the full simulator, for two reasons: rotation overflowed it, and
the octahedron's 1/√3 face normals were too coarse. `hop::lite` has neither: nothing
rotates, every face is axis-aligned, and the octahedron collides as a sphere. The same
table had shown Q8.8 with no multiply overflows at all once rotation was off.

`hop::fixed8` is `fixed12`'s design at half the bytes: an `int16_t` raw value wrapped to
16 bits by every operation, ±128 m at 3.9 mm, a multiply rounded to nearest (ties up), a
divide that truncates and saturates on zero, an exact square root, none needing more
than 32 bits. Two things in lite had to change. Its edge sweep scales a short move up
by 2^k to keep precision when squaring it, and 2^10 overflows ±128, so in `fixed8` it
stops at 2^6. And the test's "stuck" check counted a body resting on the floor as stuck,
because leapfrog leaves half a tick of gravity in a resting body's velocity. That had
been wrong for `fixed12` and `double` too, and only long runs that came to rest showed it.

The first result was worse, not better: in plain C, `fixed8` took 2.81M cycles per
simulated second against `fixed12`'s 1.57M. Partly that's the step: `fixed8` is stable
for minutes at 150 ms, but at 200 ms the scene ran away after ~200 s, so it needs a
third more ticks. Mostly it was llvm-mos's general 32-bit multiply. With `fixed8`'s
multiply (at most four 8×8 quarter-square products, ~400 cycles), divide and square
root in assembly, it came to 1.07M. With lite's broadphase, kick and bounds refresh in
16-bit assembly (the Python generator, now parametrized by value width), 0.86M. The
smaller code left room for `-O2`: 0.83M, the physics alone at 118% of real time.

The demo, four frames per 150 ms tick: 365,000 cycles a tick, 10.8 frames a second,
the scene at 40% of real time. `-DBOUNCE_FIXED12` still builds the `fixed12` version.

## 14. The trigger pad, on the C64

The full demo tints a body yellow while it touches the trigger pad; the C64 version
didn't, because nothing asked. The sprites' colours were set once at startup.

lite has the test, `simulator::overlaps`. Calling it once a tick for each body went over
memory by 319 bytes: in `fixed8` it is 1 KB of 6502 code, because every add and
subtract saturates through 32 bits, and its loop another 400. The obvious rewrites were
worse: the same arithmetic in the renderer came to 2 KB, and on raw integers still
1.5 KB, most of it copying the bodies' indices to the stack and reaching each simulator
field through a pointer, all for colliders that never change. What fitted was
different: the bodies' sizes, named once in `bounce_scene.h` and used by both the scene
and the renderer, so each body's reach is worked out at compile time. The test runs
inside the projection, which reads the positions anyway, rejects a body away from the
pad axis by axis with no multiply, and squares in 16 bits: 380 bytes.

It also had to give lite's answers exactly. The first version, with exact squares,
disagreed at tick 110: lite rounds each product to 1/256. Adding the millimetre sizes
before converting them could round differently from lite's sum of converted ones,
too. Both now follow lite. The host preview checks every tick against
`simulator::overlaps`. The colours travel with the sprites' positions, and the interrupt
writes them at the same switch.

One more lesson: the emulator check ran 9 frames, and no sprite's body touches the pad
before frame 121, so a check that passed said nothing about the colours. It runs 150 frames
now.

## 15. Every body a sprite

That left the box as the one body without a highlight: it was drawn as lines into the
bitmap, where colour is per 8×8 cell and shared with the room's lines, and all eight
sprites were taken. A doubled sprite is at most 48×42 screen pixels. Over 20 minutes
of running, the largest each body got was: box 37×39, leash 52×22, pendulum 22×59. So
the room is now drawn at 90% of the size that fills the screen. The leash fits one
sprite, the box takes the one that frees, and the pendulum keeps two.

The table script works out how near the camera each body can get, from the walls and,
for the leash, its 3 m rope (a hard limit in lite). A sprite image need only fit sizes
its body can reach. The box fits everywhere, the room's nearest corner included. The
leash fits up to the largest size seen in those 20 minutes; nearer, at the end of its
rope, it would be drawn up to 12% small. Fitting it everywhere would mean drawing the
whole room at 78%.

The box joining the pad test found a bug in it. The early-out rejected any gap larger
than the radii, but in `fixed8` a gap of up to 11/256 m squares to zero, and the box
and the pad both have radius 0, so lite counts the box as touching from 4 cm away. The
cutoff is now worked out from the rounded squares. 2 million random positions per
number type agree with `simulator::overlaps`.

With every body a sprite, a frame draws only the four springs and ropes, 4 lines
instead of 16, and a frame went from ~44,000 cycles to ~18,000. Four frames per 150 ms
tick: 261,000 cycles a tick, 15.1 frames a second, the scene at 57% of real time. Six
frames a tick give 19.5 frames a second, with the scene at 49%.

## 16. Touched between ticks

The GIF showed the octahedron's partner sphere bouncing on the pad without turning
yellow. lite tested the pad where each tick ended, and at 150 ms a sphere drops into
the floor through the 20 cm pad and is out again within one tick: in a test of a ball
bouncing on a thin pad, 41 of 60 bounces touched it only mid-tick. Full hop doesn't
miss those, because its step ends at an impact; lite's sweep carries on through the
rest of the tick.

So lite now records the triggers each body overlaps wherever its motion stops (each
impact, a rope's pull, the tick's end), and `simulator::touched` reports them; the
renderer uses that, and its own pad test is gone. The GIF's 80 ticks light 60 frames,
not 20.

Done the obvious way it cost 13,000 cycles a tick and 1 KB, past the memory left:
`overlaps` in `fixed8` is ~900 bytes of 6502 code, every array reached through the
simulator's pointer. Generated assembly for the whole test came out no smaller (each
unrolled byte operation is an absolute-indexed instruction and a patch site). What
worked: `overlaps` now rules a pair out on any axis whose gap is past the radii
before squaring, which is exactly "their bounds don't meet", so the broadphase, which
already compares each body's path with every other body's bounds, says when a
trigger's are among them, and only then does the exact test run. And written as a loop
over the axes, `overlaps` is 550 bytes. (The early-out also drops a rounding artifact:
a box 11/256 m from the pad no longer counts as touching it.)

The cost: ~4,500 cycles a tick, 15.3 frames a second down to 15.1. The render test on
the simulator needed room too: its frame list held 32 lines for 4, and its line drawer
check drew 64 lines a batch where 20 do.

## Where it stands

| | |
|---|---|
| the C64 program | `bounce.prg`, 38 KB (292 bytes left); run on an emulated C64, not yet on VICE or hardware |
| physics alone | `fixed8` at 150 ms steps: 0.84M cycles per simulated second, 117% of real time on a PAL C64 |
| with the picture, four frames a tick | 261k cycles a tick: 15.1 frames a second, 57% of real time |
| correctness | positions bit-identical to a PC run, every tick; frames, sprites and colours bit-identical to the host preview; the pad lit wherever lite saw a body touch it |
| vs. full hop | ~230 KB of executed code and an estimated 3–6 s per tick |

The code is in `include/hop/lite.h` (and `include/hop/lite/`), `include/hop/fixed8.h`, `include/hop/fixed12.h` and
`examples/c64/`.
