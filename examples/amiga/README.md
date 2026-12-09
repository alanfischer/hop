# hop on a 68020 (towards an Amiga 1200)

How fast would the bounce demo run on a stock Amiga 1200 (a 14 MHz 68EC020, 2 MB of
chip RAM, no FPU, no fast RAM)? `demo_bounce`'s room (`scenes::build_bounce`), on
hop's full simulator in `fixed16`, cross-compiled for a 68020 with GCC 13 and run on
[Musashi](https://github.com/kstenerud/Musashi), a 68020 emulator that counts cycles.
Nothing here has run on a real Amiga yet: the program is a Linux/m68k binary, which
is easy to run and check on a PC, and the same C++ an AmigaOS build would compile.

## Results

640 ticks of 16 ms (10 simulated seconds), `-O1`:

| on a stock A1200 (estimate) | mean per tick | % of real time | median tick | worst tick |
|---|---|---|---|---|
| rotation on, GCC's multiply, full polytope builds | 656 ms | 2.4% | 2.36M cycles | 6.7 s |
| rotation on, one-instruction multiply | 319 ms | 5.0% | 2.36M cycles | 2.9 s |
| rotation on, one-instruction multiply and one-face CSOs | 206 ms | 7.8% | 1.06M cycles | 2.5 s |
| … and the push-out loop fixed | 155 ms | 10.3% | 1.03M cycles | 0.83 s |
| … and edge CSOs | 153 ms | 10.5% | 1.03M cycles | 0.76 s |
| rotation off, GCC's multiply | 67 ms | 24% | | 0.24 s |
| rotation off, one-instruction multiply | 52 ms | 31% | | 0.15 s |

"Rotation off" is the same scene with every body's inertia cleared, so nothing
spins. A fast-RAM card takes 25–40% off these times. `./build.sh profile` gives the
last line of each (`FAST_MUL=0` for GCC's multiply).

Every tick's positions and orientations are bit-identical to the same build on a PC
(x86-64), with rotation on and off. The multiply and the CSO changes below leave this
scene's results bit-identical to before: the multiply always gives the same bits,
and the one-face and edge CSOs give the same answers as the full build here
(elsewhere the one-face CSO can round differently: `headless_scalars`' turntable
moved in its `fixed8` pairings). The push-out fix changes results (see 3). `float`
isn't bit-identical across the 68k and the PC, and isn't meant to be.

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

4. **What's left, with rotation on:** `world_polytope::support_pair` 16%, mostly in
   the full builds; 64-bit divides (`__divdi3`, a library call) 10%;
   `build_world_polytope` 6%. Two easy cuts, neither made here because neither
   would be bit-identical in `fixed16`: a convex's `support_pair` passes over its
   vertices twice, for d and −d, where one pass could keep the largest and the
   smallest (−d·v and −(d·v) round differently); and every build that needs the
   octahedron's edge directions works them out again from its face normals (2% of
   the cycles, and some of the divides), where they could be found once in the
   shape's own frame and rotated.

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

## GCC 13 miscompiles this

With Ubuntu's `g++-m68k-linux-gnu` (GCC 13.2), `-m68020`, hardware floating point:

- `-O0`: bit-identical to the PC for all 640 ticks, in every build tried.
- `-O1`: bit-identical in `m68k_bench.cpp`, rotation on and off. But a version of the
  benchmark that also instantiated `simulator<fixed8>` and `simulator<fixed8,
  fixed16>`, which changes what GCC inlines, went wrong with `fixed16` and rotation
  from tick 21, while `-O0` of the same file was right. So `-O1` isn't a safe
  workaround, only one that happens to hold for this file.
- `-O2` and `-Os`: wrong from the first tick, with bodies at nonsense positions and
  velocities of ±104 m/s. The same under qemu-m68k as a 68020 and a 68040, so it
  isn't qemu.
- `-O2 -fno-gcse`: with GCC's multiply (`FAST_MUL=0`) the first tick is right, but
  it parts from the PC by tick 4 (rotation on) or 5 (off); with the `muls.l`
  multiply it's wrong from the first tick. So GCSE is one trigger, and something
  else is another.
- `-O2 -fno-strict-aliasing`, `-O2 -fwrapv`: still wrong.
- The PC build is clean under UBSan and under valgrind (no uninitialised reads), and
  gives the same answer at -O0, -O1 and -O2, with `fixed16`'s default constructor
  zeroing or not.

So it looks like a GCC m68k bug, but that isn't proven: it could still be undefined
behaviour in hop that x86 doesn't expose. `./build.sh o2` shows it. To pin it down:
dump the state after each step of the first tick and diff `-O0` against `-O2` to find
the first value that differs; or move hop's functions to `-O0` one at a time with
`__attribute__((optimize("O0")))` until `-O2` is right; then reduce the function
with cvise.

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
  tick.
- `fast_fixed16_68020.h` — `fixed16`'s multiply as one `muls.l`, through its
  `HOP_FIXED16_MUL_RAW` hook.
- `profile.py` — reads them: ticks under the memory models, cycles by function and by
  instruction, calls per tick.
- `build.sh` — builds and runs all of it.
