#!/bin/sh
# Builds and runs the hop::lite 6502 benchmark and checks, with the llvm-mos SDK
# (https://github.com/llvm-mos/llvm-mos-sdk): put its bin/ on PATH, or set LLVM_MOS
# to the SDK directory.
#
#   ./build.sh          the bounce scene on the 6502 simulator: cycles per tick, and
#                       a bit-for-bit comparison with the same scene run on the host
#   ./build.sh check    the assembly arithmetic against its references, and memcpy and
#                       memset against byte loops, on the simulator
#   ./build.sh render   the renderer on the simulator: its assembly against its C++,
#                       cycles per frame, and every frame compared with the host's
#   ./build.sh c64      bounce.prg, the demo for a C64 (or an emulator such as VICE),
#                       checked on emu6502.py against the host preview
set -e
cd "$(dirname "$0")"
[ -n "$LLVM_MOS" ] && PATH="$LLVM_MOS/bin:$PATH"
command -v mos-sim-clang++ >/dev/null || { echo "llvm-mos not found: put its bin/ on PATH or set LLVM_MOS" >&2; exit 1; }
CXX=${CXX:-c++}
OUT=${OUT:-build}
mkdir -p "$OUT"

# fixed12's multiply, divide and square root in 6502 assembly, plugged in through its hooks.
MOS_FLAGS="-std=c++17 -O2 -Icompat -I../../include -include fast_fixed12.h"
MOS_FLAGS="$MOS_FLAGS -DHOP_FIXED12_MUL_RAW=fast_mul12 -DHOP_FIXED12_DIV_RAW=fast_div12 -DHOP_FIXED12_SQRT_RAW=fast_sqrt12"
# fixed8's likewise (the demo's number type: see bounce_scene.h).
MOS_FLAGS="$MOS_FLAGS -include fast_fixed8.h -DHOP_FIXED8_MUL_RAW=fast_mul8 -DHOP_FIXED8_DIV_RAW=fast_div8 -DHOP_FIXED8_SQRT_RAW=fast_sqrt8"
# hop::lite's broadphase, kick and bounds refresh in 6502 assembly, likewise.
MOS_FLAGS="$MOS_FLAGS -include fast_lite.h -DHOP_LITE_BIND=fast_lite_bind -DHOP_LITE_BROADPHASE=fast_broadphase_6502"
MOS_FLAGS="$MOS_FLAGS -DHOP_LITE_KICK=fast_kick_6502 -DHOP_LITE_REFRESH_BOUNDS=fast_refresh_bounds_6502"
MOS_FLAGS="$MOS_FLAGS -DHOP_LITE_BIND8=fast_lite_bind8 -DHOP_LITE_BROADPHASE8=fast_broadphase8_6502"
MOS_FLAGS="$MOS_FLAGS -DHOP_LITE_KICK8=fast_kick8_6502 -DHOP_LITE_REFRESH_BOUNDS8=fast_refresh_bounds8_6502"
# None of these programs puts a body to sleep or asks for its hits, and the C64's has no room for either.
MOS_FLAGS="$MOS_FLAGS -DHOP_LITE_NO_SLEEP -DHOP_LITE_NO_HITS"
MOS_SRC="fast_fixed12_6502.s fast_fixed8_6502.s fast_lite_6502.s fast_lite8_6502.s mem_6502.s"

if [ "$1" = check ]; then
	$CXX -std=c++17 -O2 -I../../include test_fast_fixed12.cpp -o "$OUT/test_fast_fixed12"
	"$OUT/test_fast_fixed12"
	mos-sim-clang++ -std=c++17 -Os -I. -Icompat -I../../include test_fast_fixed12_6502.cpp fast_fixed12_6502.s -o "$OUT/test_fast_fixed12_6502.sim"
	mos-sim "$OUT/test_fast_fixed12_6502.sim"
	echo "again, with the multiply's tables worked out at startup (as on the C64):"
	mos-sim-clang++ -std=c++17 -Os -I. -Icompat -I../../include -Wa,-defsym,FM_TABLES_AT_RUNTIME=1 test_fast_fixed12_6502.cpp fast_fixed12_6502.s -o "$OUT/test_fast_fixed12_6502_rt.sim"
	mos-sim "$OUT/test_fast_fixed12_6502_rt.sim"
	mos-sim-clang++ -std=c++17 -Os -I. -Icompat -I../../include test_fast_fixed8_6502.cpp fast_fixed8_6502.s fast_fixed12_6502.s -o "$OUT/test_fast_fixed8_6502.sim"
	mos-sim "$OUT/test_fast_fixed8_6502.sim"
	mos-sim-clang++ -std=c++17 -Os test_mem_6502.cpp mem_6502.s -o "$OUT/test_mem_6502.sim"
	mos-sim "$OUT/test_mem_6502.sim"
	exit
fi

# The scene, built on the simulator, for the 6502 programs to copy in (gen_scene_image.cpp).
scene_image() {
	mos-sim-clang++ $MOS_FLAGS gen_scene_image.cpp $MOS_SRC -o "$OUT/gen_scene_image.sim"
	mos-sim "$OUT/gen_scene_image.sim" > "$OUT/scene_image.h"
	tail -n 1 "$OUT/scene_image.h"
}

if [ "$1" = c64 ]; then
	# The multiply's tables are filled at startup, into RAM under the KERNAL; c64.ld
	# lays out memory around the two bitmaps.
	scene_image
	c64_link() {
		mos-c64-clang++ $1 -I"$OUT" -DC64R_ASM -Wa,-defsym,FM_TABLES_AT_RUNTIME=1 bounce_c64.cpp $MOS_SRC draw_6502.s c64_start.s \
			-Tc64.ld -Wl,--enable-non-contiguous-regions -Wl,-Map,"$OUT/bounce.map" -o "$OUT/bounce.prg"
	}
	# At -O2 the program fits with llvm-mos SDK v22.0.0; later releases make its code
	# ~10% bigger (see README.md), and then it's built at -Os.
	if c64_link "$MOS_FLAGS" 2> "$OUT/bounce_link.txt"; then
		cat "$OUT/bounce_link.txt" >&2
	elif grep -q "will not fit in region" "$OUT/bounce_link.txt"; then
		echo "bounce.prg doesn't fit at -O2 with this llvm-mos (v22.0.0's does): building it at -Os"
		c64_link "$(echo "$MOS_FLAGS" | sed 's/ -O2 / -Os /')"
	else
		cat "$OUT/bounce_link.txt" >&2
		exit 1
	fi
	echo "$OUT/bounce.prg: $(wc -c < "$OUT/bounce.prg") bytes"
	# Run it on a small emulated C64 and compare what it shows with the host preview.
	$CXX -std=c++17 -O2 -I../../include render_preview.cpp -o "$OUT/render_preview"
	# 40 ticks, 150 frames: past several with a body on the trigger pad (the box first, at frame 64).
	"$OUT/render_preview" "$OUT/preview.bin" 40 > /dev/null
	python3 emu6502.py c64 "$OUT/bounce.prg" "$OUT/preview.bin" 150
	exit
fi

if [ "$1" = render ]; then
	scene_image
	mos-sim-clang++ $MOS_FLAGS -I"$OUT" -DC64R_ASM render_6502.cpp $MOS_SRC draw_6502.s -o "$OUT/render_6502.sim"
	$CXX -std=c++17 -O2 -I../../include render_6502.cpp -o "$OUT/render_host"
	mos-sim "$OUT/render_6502.sim" > "$OUT/render_6502.txt" || { cat "$OUT/render_6502.txt"; exit 1; }
	"$OUT/render_host" > "$OUT/render_host.txt"
	grep -v '^frame' "$OUT/render_6502.txt"
	if [ "$(grep '^frame' "$OUT/render_6502.txt")" = "$(grep '^frame' "$OUT/render_host.txt")" ]; then
		echo "frames match the host's bit for bit"
	else
		echo "frames DIFFER from the host's" >&2
		exit 1
	fi
	exit
fi

mos-sim-clang++ $MOS_FLAGS bench_6502.cpp $MOS_SRC -o "$OUT/bench_6502.sim"
$CXX -std=c++17 -O2 -I../../include bench_6502.cpp -o "$OUT/bench_host"
echo "6502 image: $(wc -c < "$OUT/bench_6502.sim") bytes"
mos-sim "$OUT/bench_6502.sim" > "$OUT/bench_6502.txt"
"$OUT/bench_host" > "$OUT/bench_host.txt"
tail -n 2 "$OUT/bench_6502.txt"
# Same positions every tick? (Compare the hashes, not the cycle counts.)
if [ "$(awk '/^tick/ {print $6}' "$OUT/bench_6502.txt")" = "$(awk '/^tick/ {print $6}' "$OUT/bench_host.txt")" ]; then
	echo "positions match the host run bit for bit"
else
	echo "positions DIFFER from the host run" >&2
	exit 1
fi
