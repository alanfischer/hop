#!/bin/sh
# Builds and runs the hop::lite 6502 benchmark and checks, with the llvm-mos SDK
# (https://github.com/llvm-mos/llvm-mos-sdk): put its bin/ on PATH, or set LLVM_MOS
# to the SDK directory.
#
#   ./build.sh          the bounce scene on the 6502 simulator: cycles per tick, and
#                       a bit-for-bit comparison with the same scene run on the host
#   ./build.sh check    the assembly multiply against the C one, on the simulator
set -e
cd "$(dirname "$0")"
[ -n "$LLVM_MOS" ] && PATH="$LLVM_MOS/bin:$PATH"
command -v mos-sim-clang++ >/dev/null || { echo "llvm-mos not found: put its bin/ on PATH or set LLVM_MOS" >&2; exit 1; }
CXX=${CXX:-c++}
OUT=${OUT:-build}
mkdir -p "$OUT"

# The fixed12 multiply in 6502 assembly, used for every multiply in the 6502 build.
MOS_FLAGS="-std=c++17 -Oz -Icompat -I../../include -DHOP_FIXED12_MUL_RAW=fast_mul12 -include fast_mul12.h"

if [ "$1" = check ]; then
	$CXX -std=c++17 -O2 -I../../include test_fast_mul12.cpp -o "$OUT/test_fast_mul12"
	"$OUT/test_fast_mul12"
	mos-sim-clang++ -std=c++17 -Os -I. test_fast_mul12_6502.cpp fast_mul12_6502.s -o "$OUT/test_fast_mul12_6502.sim"
	mos-sim "$OUT/test_fast_mul12_6502.sim"
	exit
fi

mos-sim-clang++ $MOS_FLAGS bench_6502.cpp fast_mul12_6502.s -o "$OUT/bench_6502.sim"
$CXX -std=c++17 -O2 -I../../include bench_6502.cpp -o "$OUT/bench_host"
echo "6502 image: $(wc -c < "$OUT/bench_6502.sim") bytes"
mos-sim "$OUT/bench_6502.sim" > "$OUT/bench_6502.txt"
"$OUT/bench_host" > "$OUT/bench_host.txt"
tail -n 1 "$OUT/bench_6502.txt"
# Same positions every tick? (Compare the hashes, not the cycle counts.)
if [ "$(awk '{print $6}' "$OUT/bench_6502.txt")" = "$(awk '{print $6}' "$OUT/bench_host.txt")" ]; then
	echo "positions match the host run bit for bit"
else
	echo "positions DIFFER from the host run" >&2
	exit 1
fi
