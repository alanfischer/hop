#!/bin/sh
# Builds the bounce scene on hop's full simulator for a 68020, checks it against the
# host, and profiles it on Musashi. Needs GCC's m68k Linux cross compiler
# (m68k-linux-gnu-g++; on Ubuntu/Debian the g++-m68k-linux-gnu package), qemu-m68k
# for the checks (qemu-user), and a checkout of https://github.com/kstenerud/Musashi
# for the profile, given as MUSASHI=<dir>. The checkout is copied into the build
# folder and configured there; the original isn't touched.
#
#   ./build.sh          the 68k build against the host build, bit for bit, under qemu
#                       (fixed16, rotation on and off, 640 ticks of 16 ms)
#   ./build.sh profile  the same build on Musashi: cycles per tick under three memory
#                       models, and the functions and instructions they go on
#   ./build.sh o2       the miscompile (see README.md): -O1 and -O2 against the host
#
# OPT sets the 68k build's optimization flags (default -O3 -fno-omit-frame-pointer).
# FAST_MUL=0 builds with GCC's own fixed16 multiply and divide instead of
# fast_fixed16_68020.h.
set -e
cd "$(dirname "$0")"
M68K_CXX=${M68K_CXX:-m68k-linux-gnu-g++}
CXX=${CXX:-c++}
OUT=${OUT:-build}
N_TICKS=${N_TICKS:-640}
command -v "$M68K_CXX" >/dev/null || { echo "$M68K_CXX not found (Ubuntu/Debian: g++-m68k-linux-gnu)" >&2; exit 1; }
mkdir -p "$OUT"

INC="-I../../include -I.."
# -fno-omit-frame-pointer: without it GCC 13 miscompiles this at -O2, -O3 and -Os
# (README.md); with it, -O3 is right and 5-7% faster than -O1. Hardware floating point,
# though a stock A1200 has none: the toolchain's one libgcc is built for the FPU, and
# soft-float code linked to it gets some float conversions wrong (README.md). Only the
# scene's setup uses floating point; no FPU instruction runs inside a tick. Static, so
# emu needs no dynamic loader.
M68K_FLAGS="-std=c++17 -m68020 -static -g"
OPT=${OPT:--O3 -fno-omit-frame-pointer}
# fixed16's multiply and divide as one muls.l and one divs.l (fast_fixed16_68020.h);
# FAST_MUL=0 for GCC's own.
[ "${FAST_MUL:-1}" = 1 ] && M68K_FLAGS="$M68K_FLAGS -include fast_fixed16_68020.h -DHOP_FIXED16_MUL_RAW=fast_mul16 -DHOP_FIXED16_DIV_RAW=fast_div16 -DHOP_FIXED16_FUSED=fast_fused16"
$CXX -std=c++17 -O2 $INC m68k_bench.cpp -o "$OUT/host_bench"

# Compares a 68k build with the host's, both scene variants.
check() { # <elf> <ticks>
	ok=1
	for v in f16r f16t; do
		h=$("$OUT/host_bench" "$2" 16 $v)
		m=$(qemu-m68k -cpu m68020 "$1" "$2" 16 $v)
		if [ "$h" = "$m" ]; then echo "  $v, $2 ticks: same ($h)"; else echo "  $v, $2 ticks: DIFFERENT (host $h, 68k $m)"; ok=0; fi
	done
	[ $ok = 1 ]
}

if [ "$1" = o2 ]; then
	$M68K_CXX $M68K_FLAGS -O1 $INC m68k_bench.cpp -o "$OUT/m68k_bench_O1"
	$M68K_CXX $M68K_FLAGS -O2 $INC m68k_bench.cpp -o "$OUT/m68k_bench_O2"
	$M68K_CXX $M68K_FLAGS -O2 -fno-gcse $INC m68k_bench.cpp -o "$OUT/m68k_bench_O2_nogcse"
	echo "-O1:"; check "$OUT/m68k_bench_O1" "$N_TICKS" || true
	echo "-O2, 1 tick:"; check "$OUT/m68k_bench_O2" 1 || true
	echo "-O2 -fno-gcse, 1 tick:"; check "$OUT/m68k_bench_O2_nogcse" 1 || true
	echo "-O2 -fno-gcse, 8 ticks:"; check "$OUT/m68k_bench_O2_nogcse" 8 || true
	exit
fi

$M68K_CXX $M68K_FLAGS $OPT $INC m68k_bench.cpp -o "$OUT/m68k_bench"

if [ "$1" != profile ]; then
	command -v qemu-m68k >/dev/null || { echo "qemu-m68k not found (Ubuntu/Debian: qemu-user)" >&2; exit 1; }
	check "$OUT/m68k_bench" "$N_TICKS"
	exit
fi

# Musashi, configured for emu.cpp:
#   M68K_SEPARATE_READS on      instruction fetches come through their own callbacks,
#                               which model the 68020's instruction cache
#   M68K_INSTRUCTION_HOOK       instr_hook(pc) before every instruction: the profile,
#                               the tick marks and the Linux system calls (trap #0)
#   M68K_EMULATE_PMMU off       doesn't compile with separate reads, and isn't needed
#   FPU instructions on a 68020 (as with a 68881/68882): glibc's setjmp saves the FP
#                               registers at startup. No FPU instruction runs in a tick.
[ -n "$MUSASHI" ] && [ -f "$MUSASHI/m68k_in.c" ] || { echo "set MUSASHI to a checkout of https://github.com/kstenerud/Musashi" >&2; exit 1; }
M="$OUT/musashi"
if [ ! -f "$M/m68kops.c" ]; then
	rm -rf "$M"
	mkdir -p "$M"
	cp -r "$MUSASHI"/*.c "$MUSASHI"/*.h "$MUSASHI"/softfloat "$M"/
	sed -i \
		-e 's/^#define M68K_SEPARATE_READS .*/#define M68K_SEPARATE_READS M68K_OPT_ON/' \
		-e 's/^#define M68K_INSTRUCTION_HOOK .*/#define M68K_INSTRUCTION_HOOK M68K_OPT_SPECIFY_HANDLER\nvoid instr_hook(unsigned int pc);/' \
		-e 's/^#define M68K_INSTRUCTION_CALLBACK(pc) .*/#define M68K_INSTRUCTION_CALLBACK(pc) instr_hook(pc)/' \
		-e 's/^#define M68K_EMULATE_PMMU .*/#define M68K_EMULATE_PMMU M68K_OPT_OFF/' \
		"$M/m68kconf.h"
	sed -i '/M68KMAKE_OP(040fpu[01]/,/^}/ s/CPU_TYPE_IS_030_PLUS/CPU_TYPE_IS_020_PLUS/' "$M/m68k_in.c"
	grep -q 'SEPARATE_READS M68K_OPT_ON' "$M/m68kconf.h" && grep -q 'CALLBACK(pc) instr_hook' "$M/m68kconf.h" &&
		grep -q 'EMULATE_PMMU M68K_OPT_OFF' "$M/m68kconf.h" && [ "$(grep -c CPU_TYPE_IS_020_PLUS "$M/m68k_in.c")" -ge 2 ] ||
		{ echo "couldn't configure Musashi: has m68kconf.h or m68k_in.c changed?" >&2; exit 1; }
	cc -O2 -o "$M/m68kmake" "$M/m68kmake.c"
	"$M/m68kmake" "$M" "$M/m68k_in.c" >/dev/null
fi
for f in m68kcpu m68kops m68kdasm softfloat/softfloat; do
	[ "$M/$f.o" -nt "$M/m68kconf.h" ] || cc -O2 -w -I"$M" -c "$M/$f.c" -o "$M/$f.o"
done
$CXX -std=c++17 -O2 -I"$M" emu.cpp "$M/m68kcpu.o" "$M/m68kops.o" "$M/m68kdasm.o" "$M/softfloat/softfloat.o" -o "$OUT/emu"

for v in f16r f16t; do
	echo "== fixed16, rotation $( [ $v = f16r ] && echo on || echo off ), $N_TICKS ticks of 16 ms"
	echo "host:   $("$OUT/host_bench" "$N_TICKS" 16 $v)"
	printf "68020:  "
	PROFILE="$OUT/profile_$v.txt" TICKS="$OUT/ticks_$v.txt" "$OUT/emu" "$OUT/m68k_bench" "$N_TICKS" 16 $v
	python3 profile.py ticks "$OUT/ticks_$v.txt"
	python3 profile.py functions "$OUT/m68k_bench" "$OUT/profile_$v.txt" 12
	python3 profile.py mnemonics "$OUT/m68k_bench" "$OUT/profile_$v.txt" 6
done
