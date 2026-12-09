#!/usr/bin/env python3
"""profile.py — read emu's output for a 68020 build of m68k_bench.

  profile.py ticks <ticks.txt>                 mean and worst tick under three memory models
  profile.py functions <elf> <profile.txt> [n] cycles by function
  profile.py mnemonics <elf> <profile.txt> [n] cycles by instruction
  profile.py calls <elf> <profile.txt> <ticks> <name>...
                                               calls per tick of functions whose name contains a
                                               given text (an inlined function isn't counted)
  profile.py multiplies <elf> <mulstack.txt> <ticks> [n]
                                               multiplies per tick by where they come from: the
                                               first frame up the stack that isn't a math helper

Memory models, on top of emu's cycles (Musashi's 68020 timings: instructions from the
cache, operands over a zero-wait bus):
  ideal     emu's cycles as they are
  fast RAM  + 3 cycles per instruction-cache miss (a zero-wait 32-bit bus cycle)
  chip RAM  + 8 per miss and + 5 per data access: a stock A1200, whose CPU reaches chip RAM
            at roughly 7 MB/s (an assumption, not a measurement)
"""
import bisect
import re
import subprocess
import sys

HZ = 14.1875e6  # a PAL A1200's 68EC020
NM = 'm68k-linux-gnu-nm'
OBJDUMP = 'm68k-linux-gnu-objdump'


def models(cyc, miss, data):
    return {'ideal': cyc, 'fast RAM': cyc + 3 * miss, 'chip RAM': cyc + 8 * miss + 5 * data}


def chip(v):
    return models(v[0], v[1], v[2])['chip RAM']


def read_profile(path):
    for line in open(path):
        a, c, m, d, n = line.split()
        yield int(a, 16), [int(c), int(m), int(d), int(n)]


def ticks(path, tick_ms=16):
    rows = [tuple(map(int, l.split())) for l in open(path)]
    print(f"{len(rows)} ticks of {tick_ms} ms")
    print(f"{'model':9} {'mean cycles':>12} {'mean ms':>8} {'real time':>9} {'worst ms':>9}")
    for k in ('ideal', 'fast RAM', 'chip RAM'):
        v = [models(*r)[k] for r in rows]
        mean = sum(v) / len(v)
        print(f"{k:9} {mean:12.0f} {1e3 * mean / HZ:8.0f} {100 * tick_ms * 1e-3 * HZ / mean:8.1f}% {1e3 * max(v) / HZ:9.0f}")


def functions(elf, prof, top=30):
    syms = []
    out = subprocess.run([NM, '-C', '--defined-only', '-n', '-S', elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split(' ', 3)
        if len(parts) == 4 and parts[2] in 'tTwW':
            syms.append((int(parts[0], 16), int(parts[1], 16), parts[3]))
    starts = [s[0] for s in syms]
    tot, T = {}, [0, 0, 0, 0]
    for a, v in read_profile(prof):
        i = bisect.bisect_right(starts, a) - 1
        name = syms[i][2] if i >= 0 and a < syms[i][0] + max(syms[i][1], 1) else '?'
        t = tot.setdefault(name, [0, 0, 0, 0])
        for k in range(4):
            t[k] += v[k]
            T[k] += v[k]
    print(f"{'ideal%':>6} {'chip%':>6} {'instrs':>11} {'cyc/ins':>7}  function")
    for name, v in sorted(tot.items(), key=lambda kv: -chip(kv[1]))[:top]:
        print(f"{100 * v[0] / T[0]:6.1f} {100 * chip(v) / chip(T):6.1f} {v[3]:11d} {v[0] / max(v[3], 1):7.1f}  {name[:150]}")
    print(f"total: {T[0]} cycles, {T[3]} instructions, {T[1]} i-cache misses, {T[2]} data accesses")


def mnemonics(elf, prof, top=16):
    mn = {}
    out = subprocess.run([OBJDUMP, '-d', '--no-show-raw-insn', elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        m = re.match(r'\s*([0-9a-f]+):\s+(\S+)', line)
        if m:
            mn[int(m.group(1), 16)] = m.group(2)
    tot, T, N = {}, 0, 0
    for a, v in read_profile(prof):
        k = mn.get(a, '?')
        if not k.startswith('b'):
            k = re.sub(r'[bwl]$', '', k)  # muls.l, muls.w -> muls
        t = tot.setdefault(k, [0, 0])
        t[0] += v[0]
        t[1] += v[3]
        T += v[0]
        N += v[3]
    for k, v in sorted(tot.items(), key=lambda kv: -kv[1][0])[:top]:
        print(f"{100 * v[0] / T:5.1f}% of cycles {100 * v[1] / N:5.1f}% of instructions {v[0] / v[1]:6.1f} cycles each  {k}")


def calls(elf, prof, nticks, names):
    addr = {}
    out = subprocess.run([NM, '-C', '-n', elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        p = line.split(' ', 2)
        if len(p) == 3 and any(w in p[2] for w in names):
            addr.setdefault(int(p[0], 16), p[2][:130])
    n = {a: v[3] for a, v in read_profile(prof) if a in addr}
    for a, name in sorted(addr.items(), key=lambda kv: -n.get(kv[0], 0)):
        if n.get(a):
            print(f"{n[a] / nticks:10.1f} a tick  {name}")


# Functions a multiply is charged past, to whoever called them.
HELPERS = re.compile(r'^(mul|mul_as|dot|dot3_as|cross|length|length_squared|normalize|normalize_carefully|'
                     r'support|support_pair|add_cso_plane_pair|rotate_aabb|detail::fixed16_length|'
                     r'scalar_traits<fixed16>::sqrt|build_world_polytope)$')


def short_name(n):
    n = n.replace('hop::', '')
    n = re.sub(r'^(void|bool|int) ', '', n)
    n = re.sub(r'^world_polytope<\w+>::', '', n)
    n = re.sub(r'^(simulator|solid)<[^>]*>::', lambda m: m.group(1) + '::', n)
    n = re.sub(r'<[^()]*>(?=\()', '', n)  # template arguments before the parameters
    return re.sub(r'\(.*', '', n)


def multiplies(elf, path, nticks, top=20):
    syms = []
    out = subprocess.run([NM, '-C', '--defined-only', '-n', '-S', elf], capture_output=True, text=True, check=True).stdout
    for line in out.splitlines():
        parts = line.split(' ', 3)
        if len(parts) == 4 and parts[2] in 'tTwW':
            syms.append((int(parts[0], 16), short_name(parts[3])))
    starts = [s[0] for s in syms]

    def name(a):
        i = bisect.bisect_right(starts, a) - 1
        return syms[i][1] if i >= 0 else '?'
    src, chains, total = {}, {}, 0
    for line in open(path):
        f = line.split()
        n = int(f[-1])
        names = [name(int(a, 16)) for a in f[:-1] if int(a, 16)]
        k = next((i for i, x in enumerate(names) if not HELPERS.match(x)), len(names) - 1)
        src[names[k]] = src.get(names[k], 0) + n
        chain = ' < '.join(names[:k + 1])
        chains[chain] = chains.get(chain, 0) + n
        total += n
    print(f"{total / nticks:.0f} multiplies a tick")
    print("by source (the first frame that isn't a math helper):")
    for k, v in sorted(src.items(), key=lambda kv: -kv[1])[:top]:
        print(f"{v / nticks:8.0f} a tick {100 * v / total:5.1f}%  {k}")
    print("by chain:")
    for k, v in sorted(chains.items(), key=lambda kv: -kv[1])[:top]:
        print(f"{v / nticks:8.0f} a tick {100 * v / total:5.1f}%  {k}")


if __name__ == '__main__':
    cmd, args = (sys.argv[1], sys.argv[2:]) if len(sys.argv) > 1 else (None, [])
    if cmd == 'ticks':
        ticks(args[0], int(args[1]) if len(args) > 1 else 16)
    elif cmd == 'functions':
        functions(args[0], args[1], int(args[2]) if len(args) > 2 else 30)
    elif cmd == 'mnemonics':
        mnemonics(args[0], args[1], int(args[2]) if len(args) > 2 else 16)
    elif cmd == 'multiplies':
        multiplies(args[0], args[1], int(args[2]), int(args[3]) if len(args) > 3 else 20)
    elif cmd == 'calls':
        calls(args[0], args[1], int(args[2]), args[3:])
    else:
        print(__doc__)
        sys.exit(1)
