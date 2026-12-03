#!/bin/sh
# Builds and runs the hop::lite 6502 benchmark and checks, with the llvm-mos SDK
# (https://github.com/llvm-mos/llvm-mos-sdk): put its bin/ on PATH, or set LLVM_MOS
# to the SDK directory.
#
#   ./build.sh          the bounce scene on the 6502 simulator: cycles per tick, and
#                       a bit-for-bit comparison with the same scene run on the host
#   ./build.sh check    the assembly arithmetic against its references, on the simulator
set -e
cd "$(dirname "$0")"
[ -n "$LLVM_MOS" ] && PATH="$LLVM_MOS/bin:$PATH"
command -v mos-sim-clang++ >/dev/null || { echo "llvm-mos not found: put its bin/ on PATH or set LLVM_MOS" >&2; exit 1; }
CXX=${CXX:-c++}
OUT=${OUT:-build}
mkdir -p "$OUT"

# fixed12's multiply, divide and square root in 6502 assembly, plugged in through its hooks.
MOS_FLAGS="-std=c++17 -Oz -Icompat -I../../include -include fast_fixed12.h"
MOS_FLAGS="$MOS_FLAGS -DHOP_FIXED12_MUL_RAW=fast_mul12 -DHOP_FIXED12_DIV_RAW=fast_div12 -DHOP_FIXED12_SQRT_RAW=fast_sqrt12"
# hop::lite's broadphase, kick and bounds refresh in 6502 assembly, likewise.
MOS_FLAGS="$MOS_FLAGS -include fast_lite.h -DHOP_LITE_BIND=fast_lite_bind -DHOP_LITE_BROADPHASE=fast_broadphase_6502"
MOS_FLAGS="$MOS_FLAGS -DHOP_LITE_KICK=fast_kick_6502 -DHOP_LITE_REFRESH_BOUNDS=fast_refresh_bounds_6502"
MOS_SRC="fast_fixed12_6502.s fast_lite_6502.s"

if [ "$1" = check ]; then
	$CXX -std=c++17 -O2 -I../../include test_fast_fixed12.cpp -o "$OUT/test_fast_fixed12"
	"$OUT/test_fast_fixed12"
	mos-sim-clang++ -std=c++17 -Os -I. -Icompat -I../../include test_fast_fixed12_6502.cpp fast_fixed12_6502.s -o "$OUT/test_fast_fixed12_6502.sim"
	mos-sim "$OUT/test_fast_fixed12_6502.sim"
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
