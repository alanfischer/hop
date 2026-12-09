# hop on a 68020 (towards an Amiga 1200)

How fast would the bounce demo run on a stock Amiga 1200 (a 14 MHz 68EC020, 2 MB of
chip RAM, no FPU, no fast RAM)? `demo_bounce`'s room (`scenes::build_bounce`), on
hop's full simulator in `fixed16`, cross-compiled for a 68020 with GCC 13 and run on
[Musashi](https://github.com/kstenerud/Musashi), a 68020 emulator that counts cycles.
Nothing here has run on a real Amiga yet: the program is a Linux/m68k binary, which
is easy to run and check on a PC, and the same C++ an AmigaOS build would compile.

## Results

640 ticks of 16 ms (10 simulated seconds), soft float, `-O1`:

| on a stock A1200 (estimate) | mean per 16 ms tick | % of real time | worst tick |
|---|---|---|---|
| rotation on, as built | 656 ms | 2.4% | 6.7 s |
| rotation on, one-instruction multiply (below) | 319 ms | 5.0% | 2.9 s |
| rotation off, as built | 67 ms | 24% | 0.24 s |
| rotation off, one-instruction multiply | 52 ms | 31% | 0.15 s |

"Rotation off" is the same scene with every body's inertia cleared, so nothing
spins. A fast-RAM card takes 25–40% off these times.

Every tick's positions and orientations are bit-identical to the same build on a PC
(x86-64), with rotation on and off. `float` isn't (soft float on the 68k against SSE
on the PC), and isn't meant to be.

### Where the time goes

1. **The `fixed16` multiply: 59% of all cycles with rotation on.** `fixed16`
   multiplies through a 64-bit product, `(int64_t)a * b >> 16`. GCC builds that from
   three 43-cycle multiplies (two `muls.l` for the cross terms, one `mulu.l`) and the
   code to sign-extend their operands, where the 68020 has a single
   32×32→64 `muls.l`. Done in one instruction it gives the same bits, and the mean
   tick drops from 6.27M to 2.88M cycles with rotation on, and from 476k to 341k with
   it off:

   ```cpp
   // muls.l: 32x32 -> 64 signed; the result is the product's middle 32 bits.
   static inline int32_t mul_raw_68020(int32_t a, int32_t b) {
   	int32_t hi, lo = a;
   	__asm__("muls.l %2,%0:%1" : "=d"(hi), "+d"(lo) : "dmi"(b) : "cc");
   	return (int32_t)(((uint32_t)hi << 16) | ((uint32_t)lo >> 16));
   }
   ```

   That was measured in a patched copy of `fixed16.h`. `fixed16` has no hook for a
   platform's own multiply yet, as `fixed12` has (`HOP_FIXED12_MUL_RAW`).

2. **Polytope × polytope sweeps: about 64% of what's left with rotation on.** These
   are the octahedron against the box and the floor (`trace_pair_oriented_polytope`).
   Each sweep rebuilds their configuration-space obstacle from scratch, about 50
   candidate planes, each checked against the planes before it and each needing both
   shapes' support heights:
   - `world_polytope::support_pair`: 35%
   - `build_polytope_cso`: 18%
   - `build_world_polytope`: 11%, mostly the octahedron's edge directions (28 cross
     products of its face normals, normalised and deduplicated) worked out again on
     every sweep, though they never change in its own frame.

3. **The worst ticks are a stack.** In ticks 217–227 the box rests on the octahedron,
   which rests on the floor. While they touch, the box/octahedron and
   octahedron/floor sweeps run 20–37 times a tick instead of 2–6, and those ticks
   cost 12–29 million cycles each: 2% of the ticks, 20% of all the cycles. (Counted on
   the PC with a probe in a copy of `trace_pair_oriented_polytope`.)

4. **64-bit divides: 8–10%.** `fixed16`'s divide is a `__divdi3` library call, about
   800 a tick with rotation on.

The polytope sweep's scratch is `thread_local`. On Linux/m68k each access to it is a
`get_thread_area` system call (about 23 a tick here, which emu counts as free); an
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

## GCC 13 miscompiles this at -O2

With Ubuntu's `g++-m68k-linux-gnu` (GCC 13.2), `-m68020`:

- `-O0` and `-O1`: bit-identical to the PC for all 640 ticks, rotation on and off,
  with hardware or software floating point.
- `-O2` and `-Os`: wrong from the first tick, with bodies at nonsense positions and
  velocities of ±104 m/s. The same under qemu-m68k as a 68020 and a 68040, so it
  isn't qemu.
- `-O2 -fno-gcse`: the first tick is right, but it parts from the PC by tick 4
  (rotation on) or 5 (off). So GCSE is one trigger, and something else in `-O2` is
  another.
- `-O2 -fno-strict-aliasing`, `-O2 -fwrapv`: still wrong.
- The PC build is clean under UBSan and under valgrind (no uninitialised reads).

So it looks like a GCC m68k bug, but that isn't proven: it could still be undefined
behaviour in hop that x86 doesn't expose. `./build.sh o2` shows it. To pin it down:
dump the state after each step of the first tick and diff `-O1` against `-O2` to find
the first value that differs; or move hop's functions to `-O1` one at a time with
`__attribute__((optimize("O1")))` until `-O2` is right; then reduce the function
with cvise.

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
  (cycles, instruction-cache misses and data accesses at every instruction address)
  and the same per tick.
- `profile.py` — reads them: ticks under the memory models, cycles by function and by
  instruction, calls per tick.
- `build.sh` — builds and runs all of it.
