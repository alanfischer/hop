#!/bin/sh
# Builds bounce.adf: hop's bounce scene in fixed8 on a bare Amiga (bounce_amiga.cpp),
# a bootable floppy image for an emulator or a real machine. Needs GCC's m68k Linux
# cross compiler (g++-m68k-linux-gnu): the program uses none of Linux, only its
# compiler, with its own small runtime (rt.cpp) in place of glibc.
#
#   ./build.sh          build build/bounce.adf
#   ./build.sh run      also run it in FS-UAE as a stock A1200 (a1200.fs-uae)
#   ./build.sh run 030  ... or with a 50 MHz 68030 and fast RAM (a1200-030.fs-uae)
set -e
cd "$(dirname "$0")"
P=${M68K_PREFIX:-m68k-linux-gnu-}
OUT=${OUT:-build}
mkdir -p "$OUT"

# -msoft-float: a stock A1200 has no FPU. Only the scene's setup uses floating point,
# through rt.cpp's helpers. -fno-omit-frame-pointer: GCC 13 miscompiles this without
# it at -O2 and -O3 (../README.md).
BASE="-std=c++17 -m68020 -fno-omit-frame-pointer -fno-pie -fno-exceptions -fno-rtti
	-fno-threadsafe-statics -fno-asynchronous-unwind-tables -DHOP_THREAD_LOCAL=static -I../../../include -I../.."
FLAGS="$BASE -msoft-float ${OPT:--O2}"
${P}g++ $FLAGS -c bounce_amiga.cpp -o "$OUT/bounce_amiga.o"
${P}g++ $FLAGS -fno-builtin -fno-tree-loop-distribute-patterns -c rt.cpp -o "$OUT/rt.o"
${P}as -m68020 start.s -o "$OUT/start.o"

# The physics at -O3, with profile-guided optimization: physics.cpp is built for
# Linux/m68k with -fprofile-generate, run under qemu-m68k for the demo's own ticks
# (pgo_train.cpp), and built again for the Amiga with the profile it wrote. That lays out
# the hot paths together and the cold ones apart, which matters with a 256-byte
# instruction cache (../README.md). The training build keeps the FPU: Ubuntu's libgcc
# gets -msoft-float's conversions wrong (../README.md), and the profile is taken before
# floating point is lowered either way. PGO=0, or no qemu-m68k, builds without.
PHYS_OPT=${PHYS_OPT:--O3}
PGO=${PGO:-1}
command -v qemu-m68k >/dev/null || { [ "$PGO" = 1 ] && echo "no qemu-m68k: physics.cpp without profile-guided optimization" >&2; PGO=0; }
rm -f "$OUT/physics.gcda"
if [ "$PGO" = 1 ]; then
	T="$OUT/pgo"
	rm -rf "$T"
	mkdir -p "$T"
	${P}g++ $BASE $PHYS_OPT -fprofile-generate -fprofile-update=single -c physics.cpp -o "$T/physics.o"
	${P}g++ $BASE $PHYS_OPT -c pgo_train.cpp -o "$T/pgo_train.o"
	${P}g++ -m68020 -static -fprofile-generate "$T/physics.o" "$T/pgo_train.o" -o "$T/pgo_train"
	qemu-m68k -cpu m68020 "$T/pgo_train" ${PGO_TICKS:-1500}
	cp "$T/physics.gcda" "$OUT/physics.gcda" || { echo "no profile written" >&2; exit 1; }
	${P}g++ $BASE -msoft-float $PHYS_OPT -fprofile-use -Wno-missing-profile -c physics.cpp -o "$OUT/physics.o"
else
	${P}g++ $BASE -msoft-float $PHYS_OPT -c physics.cpp -o "$OUT/physics.o"
fi
# Linked twice, at 0 and at 0x230000: a longword that differs by exactly that much is
# an address, which boot.s relocates. (ld -q's relocations miss references to the
# linker script's own symbols.)
for base in 0 0x230000; do
	${P}g++ -m68020 -msoft-float -nostdlib -static -no-pie -Wl,--defsym=BASE=$base -Wl,-T,link.ld \
		-Wl,--build-id=none -Wl,-z,noexecstack -Wl,--no-warn-rwx-segments -Wl,-Map,"$OUT/bounce_$base.map" \
		"$OUT/start.o" "$OUT/physics.o" "$OUT/bounce_amiga.o" "$OUT/rt.o" -lgcc -o "$OUT/bounce_$base.elf"
	${P}objcopy -O binary -j .text -j .rodata -j .data "$OUT/bounce_$base.elf" "$OUT/bounce_$base.bin"
done
cp "$OUT/bounce_0.elf" "$OUT/bounce.elf"
# Nothing but rt.cpp's float helpers may do floating point. (ff1 is ColdFire's, not an
# FPU instruction: a jump table's data can disassemble as one.)
if ${P}objdump -d "$OUT/bounce.elf" | awk -F'\t' '$3 ~ /^f[a-z]/ && $3 !~ /^ff1/ { found = 1 } END { exit !found }'; then
	echo "FPU instructions in the program" >&2
	exit 1
fi

${P}as -m68020 boot.s -o "$OUT/boot.o"
${P}ld -e boot -Ttext 0 "$OUT/boot.o" -o "$OUT/boot.elf"
${P}objcopy -O binary "$OUT/boot.elf" "$OUT/boot.bin"
python3 mkadf.py "$OUT/boot.elf" "$OUT/boot.bin" "$OUT/bounce_0.elf" "$OUT/bounce_0.bin" "$OUT/bounce_0x230000.bin" 0x230000 "$OUT/bounce.adf" ${HEAP_KB:-128}

if [ "$1" = run ]; then
	cfg=a1200.fs-uae
	[ "$2" = 030 ] && cfg=a1200-030.fs-uae
	fs-uae "$cfg" --floppy_drive_0="$OUT/bounce.adf"
fi
