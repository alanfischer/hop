# hop on a 68020 (towards an Amiga 1200)

How fast would the bounce demo run on a stock Amiga 1200 (a 14 MHz 68EC020, 2 MB of
chip RAM, no FPU, no fast RAM)? `demo_bounce`'s room (`scenes::build_bounce`), on
hop's full simulator in `fixed16`, cross-compiled for a 68020 with GCC 13 and run on
[Musashi](https://github.com/kstenerud/Musashi), a 68020 emulator that counts cycles.
Nothing here has run on a real Amiga yet: the program is a Linux/m68k binary, which
is easy to run and check on a PC, and the same C++ an AmigaOS build would compile.
`bare/` goes further: the scene in `fixed8`, drawn in wireframe, booting from a floppy
image on an emulated A1200 ([below](#on-an-emulated-amiga-1200-bare)).

## Results

640 ticks of 16 ms (10 simulated seconds), `-O1` but for the last line of each:

| on a stock A1200 (estimate) | mean per tick | % of real time | median tick | worst tick |
|---|---|---|---|---|
| rotation on, GCC's multiply, full polytope builds | 656 ms | 2.4% | 2.36M cycles | 6.7 s |
| rotation on, one-instruction multiply | 319 ms | 5.0% | 2.36M cycles | 2.9 s |
| rotation on, one-instruction multiply and one-face CSOs | 206 ms | 7.8% | 1.06M cycles | 2.5 s |
| … and the push-out loop fixed | 155 ms | 10.3% | 1.03M cycles | 0.83 s |
| … and edge CSOs | 153 ms | 10.5% | 1.03M cycles | 0.76 s |
| … and cheaper builds, one-instruction divide | 146 ms | 11.0% | 0.96M cycles | 0.60 s |
| … at `-O3 -fno-omit-frame-pointer` | 139 ms | 11.5% | 0.90M cycles | 0.58 s |
| … and face planes first | 131 ms | 12.3% | 0.89M cycles | 0.58 s |
| … and no multiplying by an identity or a diagonal's zeros | 125 ms | 12.8% | 0.85M cycles | 0.55 s |
| … and a box's axes read off its rotation | 124 ms | 12.9% | 0.84M cycles | 0.55 s |
| … and each convex rotated once an orientation | 119 ms | 13.4% | 0.82M cycles | 0.51 s |
| rotation off, GCC's multiply | 67 ms | 24% | | 0.24 s |
| rotation off, one-instruction multiply | 52 ms | 31% | | 0.15 s |
| … and one-instruction divide | 46 ms | 34.5% | 0.26M cycles | 0.11 s |
| … at `-O3 -fno-omit-frame-pointer` | 43 ms | 37.2% | 0.24M cycles | 0.10 s |

"Rotation off" is the same scene with every body's inertia cleared, so nothing
spins. A fast-RAM card takes 25–40% off these times. `./build.sh profile` gives the
last line of each (`FAST_MUL=0` for GCC's multiply and divide). Changes that alter
the results also alter the path the bodies take, and with it which ticks are
expensive, so a small change in the mean can be noise; where it matters, the notes
below compare builds that take the same path.

Every tick's positions and orientations are bit-identical to the same build on a PC
(x86-64), with rotation on and off: that is the determinism `fixed16` promises, and
`./build.sh` checks it. The 68020 routines (`fast_fixed16_68020.h`) give the same
bits as hop's own code, so they keep it. Whether a change keeps the results the
same as *before* it is another matter: the one-face and edge CSOs did here, the
push-out fix, the cheaper builds and the new rounding of `fixed16`'s divide (see 4)
didn't, and nothing needs them to. Everything in 5 did, with rotation on and off. `float` isn't bit-identical across the 68k and
the PC, and isn't meant to be.

### Where the time went, and what was done

1. **The `fixed16` multiply: 59% of all cycles with rotation on.** `fixed16`
   multiplies through a 64-bit product, `(int64_t)a * b >> 16`. GCC builds that from
   three 43-cycle multiplies (two `muls.l` for the cross terms, one `mulu.l`) and the
   code to sign-extend their operands, where the 68020 has a single 32×32→64
   `muls.l`. `fast_fixed16_68020.h` does it in that one instruction, through
   `fixed16`'s `HOP_FIXED16_MUL_RAW` hook, with the same bits: the mean tick drops
   from 6.27M to 2.88M cycles with rotation on, and from 476k to 341k with it off.
   The 64-bit products written out elsewhere (`math/mixed.h`'s dot products,
   `scalar_traits`' sine and cosine) still take GCC's three.

2. **Polytope × polytope sweeps: about 64% of what was left with rotation on.** These
   are the octahedron against the box and the room (`trace_pair_oriented_polytope`).
   Each sweep built their configuration-space obstacle (CSO) from scratch: about 50
   candidate planes, each checked against the planes before it and each needing both
   shapes' support heights, after working out the octahedron's edge directions (28
   cross products of its face normals, normalised and deduplicated). Now a sweep
   first tries `build_face_cso`: when one shape stays, all sweep long, inside one face
   of a box (within its extent on the box's other two axes, and beyond its centre),
   the box is a half-space for it, and the CSO is that face's one plane, exact and
   without the edge directions. That covers about two thirds of the sweeps here, the
   octahedron over the floor or against a wall away from the floor, and took the mean
   tick from 2.88M to 1.73M cycles.

   The same goes for an edge: when the other stays inside the box's extent along one
   axis and beyond its centre on the other two, it can meet the box only through the
   two faces at that edge, or the edge itself. The box is then a wedge, and the CSO
   is the two face planes and ± (the edge × each of the other's edge directions): 14
   planes for the octahedron. That is the octahedron in the corner of the floor and
   a wall, pressed a little into each, so it pokes past the floor's edge and below
   the wall's foot. Tick 126, the worst once the stack below was fixed, went from 8.0M
   cycles to 3.9M. The box against the octahedron still builds in full: each is as big
   as the other's faces.

3. **The worst ticks were a stack.** In ticks 217–227 the box, the octahedron and the
   pendulum are jammed together, overlapping by several centimetres at the start of
   each tick, and the box/octahedron sweeps ran 20–37 times a tick instead of 2–6. Those
   ticks cost 14–24 million cycles each, 2% of the ticks and 21% of all the cycles.
   A log of each pass of `update_solid`'s loop (on the PC, from a probed copy of
   the headers) showed two things:

   - *The push-out only ever halved an overlap.* A start-of-tick overlap between two
     movable bodies is pushed apart half each, each half traced so it can't shove a
     body into a third. But a body already overlapping a third can't be pushed at all
     (its trace starts inside that one and stops at once), so its half was dropped,
     and the next pass found the overlap again, half as deep: 28.8 mm, 14.4, 7.2…,
     five or six passes, each a full sweep. Now the share one body can't take goes to
     the other (`traced_push` returns how far it got). This changes results, by design:
     overlaps are pushed fully apart in one go where they could be.
   - *Passes repeated with nothing moved.* A body wedged in one neighbour finds it
     again on every pass (a trace starting inside reports a hit at once, whichever
     way it heads), until the five-entry slide-plane list fills. When a pass moves
     neither body, and leaves the move as it was, the next is the same pass again, so
     the loop now stops there. Results are bit-identical to running them out (this
     scene for 2000 ticks, in all four variants, and `headless_scalars`).

   Those ticks are now 4.0–7.2M cycles, 9% of all of them. What's left there is real
   work: one or two passes a body, each with full box/octahedron builds. The
   overlaps themselves come back every tick, by centimetres. Where from is a physics
   question rather than a speed one; turning is a candidate, since the sweeps move a
   body at a fixed orientation.

4. **Cheaper builds, and the divide.** A convex's `support_pair` now makes one pass
   over its vertices for d and −d, keeping the highest and the lowest; and a
   convex's edge directions are worked out once, in its own frame, and cached on its
   `convex_solid` like its vertices, where every build that needed them crossed and
   normalised its 28 pairs of rotated face normals. Together, under 1%: most support
   heights are a box's, which were cheap already.

   64-bit divides were 9–10%, through `__divdi3`, libgcc's general 64-by-64 routine:
   2000–4000 cycles a call, about 50 calls a tick. The 68020's `divs.l` divides a
   64-bit register pair by 32 bits in one instruction. `fixed16`'s divide was
   `(a << 32) / b >> 16`, rounding toward zero and then toward −∞, which `divs.l`
   doesn't match; it is now `(a << 16) / b`, toward zero, like `fixed12`'s, behind
   an `HOP_FIXED16_DIV_RAW` hook that `fast_div16` fills with `divs.l` (falling back
   to the C expression on the rare overflow, to keep the same bits; checked against
   it on 2 million pairs). `fixed16`'s square root, which every length takes, did
   three such divides of its own, and now goes through the same one. Between builds
   that take the same path, with and without the hook, the mean tick drops 4.8% with
   rotation and 5.2% without; `__divdi3` is gone from the profile.

   **What was left then, with rotation on:** `world_polytope::support_pair` 12%,
   mostly in the box/octahedron builds; `hop::support` (the GJK sweeps' convex
   support) 7%; `build_world_polytope` 6%; the rotation-by-matrix `mul` 5%.

5. **Fewer multiplies.** At `-O3` the multiplies were 39% of the cycles with rotation
   on: about 9,200 a tick, every one the single `muls.l` of item 1, at 45 cycles.
   emu's `MULSTACK` records the call stack at each one (read off the frame-pointer
   chain) and `profile.py multiplies` charges it to the first caller that isn't a
   math helper: 38% were in the polytope sweeps, 23% in the GJK sweeps, 17% in
   rotation dynamics, 13% in contacts and constraints. Four changes took them to
   about 7,000 a tick, with the same results bit for bit. Rotation off
   doesn't take these paths and is unchanged.

   - *Face planes first.* The full CSO builds were fewer than thought, about 0.3 a
     tick, and 98% of them ended in a miss; one of the 14 face planes alone kept the
     bodies apart all the way along the motion in 93% of those misses (counted on the
     PC). A sweep's distance is the largest over the CSO's planes, so such a plane
     proves the miss the full set would find, and the 36 edge × edge planes, each a
     cross product, a normalisation and two support heights, are skipped. Building
     each pair's CSO once a tick, the first lever below as it was, would have saved
     far less: 61% of the full builds repeat a pair within its tick, but there are
     few of them.
   - *No multiplying by an identity, or by a diagonal's zeros.* A shape's world
     rotation is its solid's orientation times its local rotation, which no shape
     here has: that product is now a copy (`world_rotation`), the exact result. The
     world inverse inertia's R·D scales R's columns rather than take a full product.
   - *A box's axes read off its rotation.* R times a unit axis is R's column.
   - *Each convex rotated once an orientation.* The polytope builds rotated each
     body's vertices, face normals and edge directions 2.7 times a tick. The shape
     now keeps them with the rotation they were made for (`shape::rotated_convex`),
     cleared when the shape changes.

   Cheaper multiplies don't pay on a 68020. Only 35% of them have both operands in
   16 bits, where `muls.w` (27 cycles) gives the same bits; checking that costs about
   25 cycles on every multiply, and the code would crowd the 256-byte instruction
   cache. A 16-bit rotation type doesn't help much either (see the levers below).

   **What's left, with rotation on:** multiplies are 36% of the cycles. By where
   they come from: the GJK sweeps 26% (`gjk_core_distance` 18%, 11 points of it the
   support over a convex's vertices; `conservative_advance` 5%;
   `trace_pair_gjk` 3%), `integrate_angular` 12%, the rest of the polytope sweeps
   11%, the one-face test 11%, `constraint_force_on` 9%, the rotated bounds 5%.

The polytope sweep's scratch is `thread_local`. On Linux/m68k each access to it is a
`get_thread_area` system call (about 25 a tick here, which emu counts as free); an
AmigaOS build would pay whatever its compiler does for `thread_local` instead.

### The cycle model

Musashi's 68020 timings assume every instruction comes from the cache and every
operand over a zero-wait bus. emu also simulates the 68020's 256-byte instruction
cache (64 longwords, direct mapped) and counts data accesses, and `profile.py`
applies three memory models:

| model | cycles |
|---|---|
| ideal | Musashi's |
| fast RAM | + 3 per instruction-cache miss |
| chip RAM (a stock A1200) | + 8 per miss, + 5 per data access |

The chip RAM model assumes the CPU reaches chip RAM at about 7 MB/s: 8 cycles a
longword where a zero-wait bus takes 3. That is an assumption, not a measurement;
display DMA, and the data cache a 68030 has and a 68020 doesn't, aren't modelled.

## Towards real time with rotation

Open work, measured on emu at the state above (10 simulated seconds each, chip RAM
model unless noted). A tick costs about the same whatever its length, once it's
20 ms or more:

| physics tick | rotation on, per tick | % of real time | rotation off | % of real time |
|---|---|---|---|---|
| 16 ms (60 Hz) | 119 ms | 13.4% | 43 ms | 37% |
| 20 ms (50 Hz) | 133 ms | 15% | 55 ms | 36% |
| 33 ms (30 Hz) | 151 ms | 22% | 52 ms | 63% |
| 50 ms (20 Hz) | 156 ms | 32% | 55 ms | 91% |
| 50 ms, fast RAM | 98 ms | 51% | 32 ms | 158% |

So physics at 20–25 Hz, with the display interpolated between ticks, is the first
step: rotation off is then about real time on a stock A1200. Rotation on is still
about 3× short, and 6× once rendering needs half the frame.

Levers:

1. **Build each pair's CSO once a tick.** Measured, and not worth it: see 5 above.
   Face planes first, and each convex rotated once an orientation, did that job.
2. **Build at `-O3 -fno-omit-frame-pointer`**, which works around the GCC bug
   (below). Done: 5% with rotation, 7% without (`-O2`: 2%).
3. **The GJK sweeps**, now the largest source of multiplies (26% of them): the
   support over a convex's vertices at every GJK step, and the rotations into and
   out of a shape's frame around it. Not looked at yet.
4. **Hot loops in assembly** (dot products and the support loops: one 64-bit sum,
   one shift), as the C64 port did. A guess: 10–20%.
5. **A 16-bit rotation scalar**, so rotation products take `muls.w` (about 28
   cycles to 43). Weaker than it looked: most rotation products are a rotation
   times a 32-bit position or vector, and the 68020 has no 16×32 multiply, so those
   would still take `muls.l`. Only rotation × rotation and rotation × unit vector
   would gain, and `fixed8` is too coarse for it, with no Q1.15 type yet.

A stock A1200 would also need a scene built for it: fewer rotating polytopes, the
rest spheres and capsules (the cheaper GJK path). Measuring a slimmed-down scene
would show how many rotating polytopes it carries.

With an accelerator it looks within reach: a 68030 at 50 MHz with fast RAM (a
Blizzard 1230, say) would, scaling these cycle counts by its clock, take about 30 ms
a 50 ms tick, real time at 20 Hz with some room to render. A 68040 or 68060 card
would run it comfortably. That is an estimate, not a measurement: a 68030 timing
mode in emu (its data cache included) would replace it.

Suggested order: target a 68030/50 with 20–25 Hz physics; look at the GJK sweeps;
then measure a slim scene for a stock A1200.

### Cheaper maths

Two changes in the library, made for the A1200 but for every fixed-point build:

1. **No world inertia for a sphere-like body.** When a body's inverse inertia is
   the same on every axis (a sphere, a cube), its world inverse inertia is that
   scalar whatever the orientation, so the 27 products a tick that rebuild it are
   skipped and applying it is a scale. A quaternion already of unit length (its
   squared length exactly one) skips its square root and divide, and `fixed8`'s
   square root is its own 12-step loop rather than a call into `fixed12`'s. Float
   and double keep the full products, so their results are unchanged. 1–1.5% a tick
   on emu's chip-RAM model.
2. **Fused sums of products** (`hop/math/fused.h`). Dot and cross products, matrix
   and quaternion products, and `mixed.h`'s same-type dots add their products
   exactly in a wide accumulator and round once, to nearest, instead of rounding
   each. For `fixed8` that is a 32-bit sum of 16×16 products and one shift; for
   `fixed16` on the 68020, `fast_fused16` keeps the 64-bit sum in two registers
   (`muls.l` into a pair, `add.l`/`addx.l`) through the `HOP_FIXED16_FUSED` hook,
   where GCC's own 64-bit arithmetic spilled to the stack.

Measured on emu over 2,000 ticks, chip-RAM model, against the code before both:

| bench | change per tick |
|---|---|
| `fixed8`, rotation on (`f8r`, the demo's) | −15.5% |
| `fixed8`, rotation off | −2.4% |
| `fixed16`, rotation on | +10.5% |
| `fixed16`, rotation off | +0.7% |

`fixed16`'s primitives are faster (dot −7%, cross −12%, matrix × vector −17%,
quaternion product −10%; only quaternion to matrix is slower, +64%, about 0.3% of a
tick), but its scene plays out differently: rounding to nearest keeps the spinning
bodies' rate where truncation bled it away, so they hit more (30 normal solves a tick
against 20). The hashes moved; the 68020's still equal the PC's in every mode.

Accuracy improved with it, measured by `headless_scalars` against `double` over 60
simulated seconds: a free body's spin in `fixed16` holds 102% of its rate where it
held 80%, `fixed8`'s angle error is 141° where it was 180°, and a `fixed8` body
settles 1.1 mm into the floor where it sank 3.2 mm. `fixed12`'s rate improves the
same way (110% to 102%), but its angle error grew (29° to 67°): that is dominated
by quantizing the angle turned in one tick, whose error swings from −1.6% to +1.1%
with the spin rate, and the unfused build's rate had drifted to where the error
happened to be smaller. A finer rotation scalar (`simulator<fixed12, fixed16>`) is
still the way to spin accurately in `fixed12`.

The C64 (`hop::lite`, `fixed8` and `fixed12`) is unchanged, cycle for cycle: its
6502 multiply is a table lookup a product, which a wider sum would only slow, so
`hop::lite` keeps its sums written out.

## GCC 13 miscompiles this

With Ubuntu's `g++-m68k-linux-gnu` (GCC 13.3), `-O2` and `-Os` builds go wrong from
the first tick, with bodies at nonsense positions. It is a GCC bug, not undefined
behaviour in hop. It hits a function that doesn't keep a frame pointer and pushes a
64-bit argument worked out from one of its own stack arguments. In one line:

```c
long long f(int ticks, int ms) { return ((long long)ms << 32) / 1000; }
```
```
f:  pea 1000.w              | the divisor, 8 bytes
    clr.l -(%sp)
    subq.l #8,%sp           | room for the dividend
    move.l %sp,%a0
    move.l 16(%sp),(%a0)    | ms is at 24(%sp): 16(%sp) is the return address
    clr.l 4(%a0)
    jsr __divdi3
```

That is `-O2 -m68020`; `-O1`, `-Os` and `-m68000` to `-m68060` give the same. Under
qemu, `f(640, 16)` is wrong at `-O1`, `-O2` and `-Os`, and right at `-O0` and with
`-fno-omit-frame-pointer`.

Before register allocation the dividend's push is one instruction,
`(set (mem:DI (pre_dec sp)) (ashift:DI (sign_extend:DI (mem argptr+12)) 32))`
(m68k.md's `ashldi_extsi`), which reads `ms` before it moves the stack pointer. That
pattern's destination must be offsettable (`=ro`) and `-(%sp)` isn't, so reload (GCC
13 still uses the old reload for m68k, not LRA) splits it: `sp -= 8`, `a0 = sp`,
store through `a0`. It has already turned `argptr+12` into an offset from `%sp`,
right for the push, and doesn't add the 8 bytes it now takes off `%sp` first. With
a frame pointer the argument is read as `12(%fp)` and nothing goes wrong.

In hop it is `fixed16::from_milli` (`m·2³² / 1000`), inlined into `run<fixed16>` in
`m68k_bench.cpp`: `dt` is worked out from the return address. That is the only
instance in the `-O2` build, and there is none in the `-O1` one. Whether `run` keeps
its frame pointer depends on how many registers it needs, so `-O1` being right is
luck, not a fix: the one-liner is wrong at `-O1`, and a version of the benchmark
that also instantiated `simulator<fixed8>` went wrong at `-O1` too. `-O2 -fno-gcse`
seemed to help for the same reason. GCC's debug counters (`-fdbg-cnt=pre_insn:N`,
bisected) found the trigger in GCSE's partial-redundancy elimination: it moves a
stack address into a register, which frees `%a6` from being the frame pointer.

**The workaround is `-fno-omit-frame-pointer`.** With it, `-O2` and `-O3` are
bit-identical to the PC for all 640 ticks, with rotation on and off and with either
multiply. Every build takes the same path, so the cycle counts compare exactly
(chip RAM model, mean per tick):

| build | rotation on | rotation off |
|---|---|---|
| `-O1` | 146 ms | 46 ms |
| `-O1 -fno-omit-frame-pointer` | 147 ms | 46 ms |
| `-O2 -fno-omit-frame-pointer` | 144 ms | 45 ms |
| `-O3 -fno-omit-frame-pointer` | 139 ms | 43 ms |

The frame pointer costs next to nothing, so `build.sh` builds at `-O3
-fno-omit-frame-pointer` (`OPT=-O1 ./build.sh` for the old build), and `./build.sh o2`
still shows the bug.

Not yet reported to GCC, as far as found: a web search turned up no matching report
(PR123853, also m68k wrong code, is a different bug about moves through `(An)+` and
`-(An)`), but GCC's Bugzilla itself wasn't searched. Only GCC 13.3 was tested;
whether GCC 14 or 15 still have it isn't known.

**Not `-msoft-float` with this toolchain.** Ubuntu ships one libgcc for m68k, built
for the FPU, and its soft-float helpers use FPU instructions: `__fixsfsi`, for one,
loads its argument into an FPU register. Code built with `-msoft-float` and linked to
it got some `float` conversions wrong: at `-O0` the scene's negative constants lost
their sign, putting the floor at z = +0.5. Which conversions go through the helpers,
rather than being folded at compile time, depends on the optimization level and on
inlining. The physics doesn't use floating point (no FPU instruction runs inside a
tick, and no float helper is called), so `build.sh` builds with the FPU and the
cycle counts are what a stock A1200 would spend on the ticks. An AmigaOS toolchain
with a real soft-float library wouldn't have this problem.

## On an emulated Amiga 1200 (`bare/`)

The bounce scene in `fixed8`, positions and rotation both, as a bootable floppy image
(`bare/build/bounce.adf`) that runs on the bare machine: the boot block loads it,
stops the operating system and jumps to it, and from there it's the custom chips and
the scene. Wireframes, a static room and a HUD: real and simulated time, ticks a
second, frames a second, the physics' and the drawing's cost, and, from tick 512, a
hash of every body's position and orientation. It is the hash `m68k_bench 512 40 f8r`
prints on a PC (`09968982239ba0d6`), so the Amiga's run is bit-identical to the PC's.

Recorded in [FS-UAE](https://fs-uae.net) 3.1.66 in its cycle-exact mode, with the
AROS Kickstart replacement built into it (no Amiga ROM needed), about 75 s each. The
physics and drawing columns are the HUD's means over the whole run; drawing is the
CPU's part of a frame (the blitter draws the lines while the physics runs):

| machine | physics, per tick | drawing, per frame | real time | frames a second |
|---|---|---|---|---|
| stock A1200: 68EC020 at 14 MHz, chip RAM only | 74 ms | 30 ms | 43% | 5.6 |
| stock A1200 with 4 MB of fast RAM (a trapdoor card) | 47 ms | 22.4 ms | 66% | 8.5 |
| A1200 with a 68030 at 50 MHz and fast RAM | 42 ms | 14.5 ms | 78% | 10.2 |

A tick is 10/256 s (39 ms, `fixed8`'s nearest to 40 ms; `tick_raw` in `physics.h`), so
real time is a tick every 39 ms; the loop runs at most two ticks a frame and lets the
rest go, so the scene runs in slow motion rather than falling behind. Until the last
change below the tick was 5/256 s (19.5 ms), and the same runs gave 28% of real time and
7.4 frames a second on the stock machine, 53% and 13.6 on the 68030. Before the cheaper
`fixed8` maths below, 27% and 7.0, and 49% and 12.6; before the face-plane early out,
23% and 6.0, and 38% and 9.9. Before the profile-guided physics and the blitter queue,
19% and 5.0 on the stock machine, and 33% and 8.5 on the 68030. Before the cheaper
maths further below, 17–18% and 4.4–4.8 on the stock machine, and 30–32% and 7.8–8.3 on
the 68030.

Half of the stock machine's time is the 68020 waiting on chip RAM, and little of that
is the custom chips' share of the bus: turning the bitplanes off while the physics
ran took a tick from 73.7 ms to 71.7 ms. The rest is chip RAM's own pace, an access at
a time for every instruction fetch the 256-byte cache misses and every operand, so
the cure is memory off the chip bus: the same 68020 with a 4 MB fast RAM card
(`a1200-fast.fs-uae`) runs the physics 1.56× as fast and draws a third faster.

The 68030 is only 1.7–2× the stock machine although its clock is 3.5× faster. Fast
RAM and the 68030's data cache should help more than that, so this may be FS-UAE's
68030 timing rather than the chip's (its `uae_cpu_data_cache` option made no
difference): the estimate above, of 30 ms a tick on a 68030/50, came from scaling
emu's cycle counts by the clock. Real hardware would settle it.

Drawing: the blitter clears the back buffer while the CPU projects about 140
vertices, then draws about 200 line segments a frame in its line mode, one blit per
bitplane a line's colour sets. Skipping the clipping for lines already on the screen
and setting up each line once for all its planes took 52 ms to 45 ms on the stock
machine. Physics is the limit either way.

### Profile-guided physics, and the blitter queue

On emu's chip-RAM model the demo's physics (`m68k_bench 1000 20 f8r`) is half
waiting on memory: 52% of a tick is the 68020's own cycles, 30% instruction-cache
misses (its cache is 256 bytes, and the code a tick runs is tens of kilobytes) and 18%
data accesses. The misses are spread thin: by source line, the hottest are the
multiplies themselves, and the support loop over a convex's vertices is under 1%. So
a few loops in assembly wouldn't help much; the layout of all of it would.

1. **Profile-guided optimization (PGO).** `physics.cpp` is now its own translation
   unit, built at `-O3` with GCC's profile of itself: `build.sh` compiles it with
   `-fprofile-generate` for Linux/m68k, runs it under qemu-m68k for the demo's own
   1,500 ticks (`pgo_train.cpp`, which prints the tick-512 hash: the same), and
   compiles it again for the Amiga with `-fprofile-use`. GCC then inlines and lays out
   the hot paths together and compiles the cold ones for size. It is an ordinary
   compile from the same source, regenerated on every build; nothing is done to the
   binary afterwards. On `m68k_bench` it took the chip-RAM model's mean tick from
   1.34M cycles to 1.15M (−14%), and a profile trained on 60 ms ticks still gave −13%
   on 20 ms ones, so it isn't tuned to one run. It is tuned to the scene and the
   number type, though: the same profile made `fixed16`, which the training never
   ran, 30% slower. Another scene needs its own training run. The drawing stays at
   `-O2` in its own translation unit (see the `-O3` crash below).
2. **The blitter queue.** The CPU used to wait for the blitter before each line's
   blit. Now it works out every blit of a frame into a queue and goes back to the
   physics; the blitter's interrupt (level 3, installed at the vector base, which
   `start.s` reads through exec's `Supervisor()`) starts each next blit, and the
   frame's last entry writes its copper list. The CPU draws the next frame only once
   that one has been shown since a vertical blank. The overlap gained less than
   hoped: the blitter's own share was small, and while it runs it takes most of chip
   RAM's time, which on a stock A1200 holds the CPU's code and data too.
3. **Less to draw.** The HUD is written into the room's plane, which no frame clears,
   once a second instead of into every frame. The spheres and capsules are drawn with
   8-point arcs, not 12-point, and a sphere's outline is an octagon, not a 16-gon:
   about 140 vertices to project and 200 lines a frame instead of 190 and 276.

Taking them apart on the stock machine (FS-UAE, run means):

| build | physics, per tick | drawing, per frame | real time | frames a second |
|---|---|---|---|---|
| before | about 77 ms | 45 ms | 19% | 5.0 |
| 2 and 3, physics at `-O2` | 81.6 ms | 30.3 ms | 20% | 5.1 |
| … physics at `-O3` | 76.6 ms | 30.2 ms | 21% | 5.4 |
| … and PGO | 68.3 ms | 30.1 ms | 23% | 6.0 |
| … and the face-plane early out | 55.9 ms | 30.2 ms | 27% | 7.0 |
| … and cheaper `fixed8` sqrt, sin and cos, bounds and spin | 52.3 ms | 30.1 ms | 28% | 7.4 |
| … and a 39 ms tick | 73.7 ms | 30.2 ms | 43% | 5.6 |

The first line's physics is worked out from its tick count, frame count and drawing
time, as its HUD showed only one-second averages. Drawing a frame costs a third less,
and the physics about 6% more, from sharing chip RAM with the blitter.

### A face-plane early out for sphere and capsule against a convex

The scene's small octahedron has a sphere on a spring to it, so the broadphase pairs
them nearly every tick while they are well apart. hop sweeps a sphere or capsule
against a convex by conservative advancement, with an exact closest point when one of
the convex's faces holds it and GJK when an edge or a vertex does; for a sphere off
to the octahedron's side, that is GJK, about six calls a tick at a square root an
iteration. A probe of `m68k_bench` showed two to three such sweeps a tick that
could never hit, holding 96% of the GJK calls the convex sweeps made.

Now `trace_pair_gjk` first measures the core (the sphere's centre or the capsule's
segment) against each face plane, as the oriented polytope path already does against
its CSO: a face plane's distance is a lower bound on the distance to the convex, and
linear along the core and along the sweep, which only translates. So if one face keeps
both ends of the core clear of the radii, by twice the contact tolerance, at both ends
of the motion, it returns the sweep's clean miss without running it. It is the same answer the sweep gives, so
every hash is unchanged (`fixed8`, `fixed16` and `float`, with and without rotation,
at 16, 20 and 60 ms ticks). On emu's chip-RAM model it took a 20 ms tick from 1.17M
cycles to 0.91M (−22%), and on the stock machine in FS-UAE the physics from 68.3 ms a
tick to 55.9 ms.

### Cheaper `fixed8` maths for the spin

A body's spin, `integrate_angular`, was 13.5% of a tick, about 9 calls a tick at 13,000
chip-RAM cycles each: the quaternion step's sine and cosine, three square roots, and
then the rotation matrix, the world inverse inertia and the world bound it refreshes.
Four changes, each giving the same bits as before (every hash unchanged), took a 20 ms
tick from 907,576 to 849,306 cycles (−6.4%), and the spin itself by a quarter:

1. **`fixed8`'s square root** (5.8% of the tick, all callers) was a 12-step digit
   loop. Now a 768-entry table gives a bound just above the root, one Newton step
   lands on it or one above, and one comparison settles it: one divide in place of the
   loop. `test_fixed8` checks every raw value against the true floor root. −3.0%.
2. **`rotate_aabb`** (4.2%, refreshing each spun body's world bound) in a fixed-point
   type skips R·c for a centred box, and for a cube's or a sphere's equal half-extents
   takes one product a row, each row's |R| summed first: the products' sum is exact
   before its one rounding, so it is the same number. −1.2%.
3. **`fixed8`'s sine and cosine** below 1 rad come from a table that fixed16's
   polynomial (now `constexpr`) fills at compile time with its own results, checked
   for every raw value; `fixed8` is 16 bits, so every input can be checked.
4. **The applied torque**, rotated into the body frame and scaled by the inverse
   inertia, is skipped when there is none, as for every body here, whose springs hold
   them at their centres. 3 and 4 together −2.4%.

### A 39 ms tick

A tick costs about the same whatever its length (see "Towards real time with
rotation": the work is per pair and per contact, not per second), so doubling it,
from 5/256 s to 10/256 s, buys simulated time: on the stock machine a tick went from
52 ms to 74 ms (+41%) for twice the time, and the scene from 28% of real time to 43%,
the 68030 from 53% to 78%. The scene stays in the room and lively for a minute and
more (`fixed8` at 39 ms, checked on a PC), but plays out differently, so the HUD's
hash is a new one, `m68k_bench 512 40 f8r`'s. The frame rate falls, from 7.4 to 5.6,
as each frame now carries two 74 ms ticks: letting a frame carry just one would give
about 9.6 frames a second at about 37% of real time.

### How it's built

`bare/build.sh` compiles the scene with the same m68k Linux cross compiler, but links
none of Linux: `rt.cpp` is the runtime in place of glibc (`memcpy` and friends, a bump
allocator, the few libstdc++ entry points hop's headers reach) and `start.s` the entry.
The scene's setup uses `float`, so the program is built `-msoft-float` with its own
soft-float helpers (`softfloat.h`, checked against the host's floats by
`test_softfloat.cpp`): Ubuntu's libgcc helpers use FPU instructions (see the note
under the GCC bug), and a stock A1200 has no FPU. The build fails if any FPU
instruction is in the program. `HOP_THREAD_LOCAL=static`: there are no threads, and
no thread-local storage.

`boot.s` is the disk's boot block. It allocates the program's memory (fast RAM where
there is some) and 80 KB of chip RAM for the screens, reads the image with
trackdisk a cylinder at a time, relocates it, and jumps to it with the operating
system off. If it can't, it turns the screen red (no memory), magenta (no chip RAM)
or blue (a read failed). The relocations come from linking the program twice, at 0
and 0x230000, and taking every longword that differs by exactly that: `ld -q`'s
relocation records left out references to the linker script's own symbols, and the
first version's bss clearing wiped AROS's memory.

The physics (`physics.cpp`) is built at `-O3` with profile-guided optimization
(above; `PGO=0` without it, and without it anyway when there is no qemu-m68k), the
rest at `-O2`. A `-O3` build of the whole program with timing instrumentation crashed
in the line drawing (a write to address 0x2a, then an illegal instruction) where
`-O1` and `-O2` ran; the clean `-O3` build runs, and the cause wasn't found.

```bash
cd bare
./build.sh            # build/bounce.adf
./build.sh run        # in FS-UAE as a stock A1200
./build.sh run 030    # ... with a 68030/50 and fast RAM
```

`amiga_emu.cpp` runs the image on Musashi without the chips (the blitter's clear
emulated, its lines not drawn, every blit finished at once with its interrupt), in
user mode as from the boot block, for checking the program's own code: exceptions
reported with their offset in the image, a PPM of every tenth frame, and with
`PROFILE=<file>` Musashi's cycles at every address, for `profile.py functions` with
`build/bounce_0.elf` (zero-wait timings: no chip RAM, no DMA). It is built from the
Musashi that `../build.sh profile` configures.

## Building

Needs GCC's m68k Linux cross compiler (`g++-m68k-linux-gnu` on Ubuntu or Debian),
qemu-m68k (`qemu-user`) for the checks, and a checkout of
[Musashi](https://github.com/kstenerud/Musashi) for the profile (tested at commit
`313ebf1`).

```bash
./build.sh
```

builds `m68k_bench.cpp` for a 68020 and for the host, runs the 68k one under qemu and
checks that the two agree, bit for bit, with rotation on and off.

```bash
MUSASHI=/path/to/Musashi ./build.sh profile
```

runs it on Musashi instead: cycles per tick under the three memory models, the
functions they go on, and the instructions. The checkout is copied into the build
folder and configured there (`build.sh` lists the changes).

```bash
./build.sh o2
```

compares `-O1`, `-O2` and `-O2 -fno-gcse` builds with the host.

## Files

- `m68k_bench.cpp` — the scene, with `tick_mark` and `stop_mark` around the updates
  for emu to watch. Prints a hash of every body's position and orientation, taken
  little-endian so the big-endian 68k and the PC agree.
- `emu.cpp` — runs a static Linux/m68k program on Musashi as a 68020: an ELF loader
  and the dozen system calls glibc's startup and `printf` make. Writes a profile
  (cycles, instruction-cache misses and data accesses at every instruction address,
  for every tick or, with `PROFILE_TICKS=lo-hi`, a range of them) and the same per
  tick; with `MULSTACK`, the call stack at every multiply.
- `fast_fixed16_68020.h` — `fixed16`'s multiply as one `muls.l` and its divide as
  one `divs.l`, through its `HOP_FIXED16_MUL_RAW` and `HOP_FIXED16_DIV_RAW` hooks,
  and its fused sums of products (`fast_fused16`) in a register pair, through
  `HOP_FIXED16_FUSED`.
- `profile.py` — reads them: ticks under the memory models, cycles by function and by
  instruction, calls per tick, multiplies by where they come from.
- `build.sh` — builds and runs all of it.
- `bare/` — the scene on an emulated A1200: `physics.cpp` and `physics.h` (the
  simulator and the scene), `pgo_train.cpp` (its training run for PGO),
  `bounce_amiga.cpp` (drawing, the blitter queue, HUD), `rt.cpp`, `softfloat.h` and
  `start.s` (the runtime, the blitter interrupt), `boot.s` and `mkadf.py` (the boot
  block and the disk image), `link.ld`, the two FS-UAE configurations,
  `amiga_emu.cpp` and `test_softfloat.cpp`.
