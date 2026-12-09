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
FLAGS="-std=c++17 -m68020 -msoft-float ${OPT:--O2} -fno-omit-frame-pointer -fno-pie -fno-exceptions -fno-rtti
	-fno-threadsafe-statics -fno-asynchronous-unwind-tables -DHOP_THREAD_LOCAL=static -I../../../include -I../.."
${P}g++ $FLAGS -c bounce_amiga.cpp -o "$OUT/bounce_amiga.o"
${P}g++ $FLAGS -fno-builtin -fno-tree-loop-distribute-patterns -c rt.cpp -o "$OUT/rt.o"
${P}as -m68020 start.s -o "$OUT/start.o"
# Linked twice, at 0 and at 0x230000: a longword that differs by exactly that much is
# an address, which boot.s relocates. (ld -q's relocations miss references to the
# linker script's own symbols.)
for base in 0 0x230000; do
	${P}g++ -m68020 -msoft-float -nostdlib -static -no-pie -Wl,--defsym=BASE=$base -Wl,-T,link.ld \
		-Wl,--build-id=none -Wl,-z,noexecstack -Wl,--no-warn-rwx-segments -Wl,-Map,"$OUT/bounce_$base.map" \
		"$OUT/start.o" "$OUT/bounce_amiga.o" "$OUT/rt.o" -lgcc -o "$OUT/bounce_$base.elf"
	${P}objcopy -O binary -j .text -j .rodata -j .data "$OUT/bounce_$base.elf" "$OUT/bounce_$base.bin"
done
cp "$OUT/bounce_0.elf" "$OUT/bounce.elf"
# Nothing but rt.cpp's float helpers may do floating point.
if ${P}objdump -d "$OUT/bounce.elf" | awk -F'\t' '$3 ~ /^f[a-z]/ { found = 1 } END { exit !found }'; then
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
