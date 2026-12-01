#!/usr/bin/env bash
# bench_compare.sh — A/B the hop benchmarks between two git refs.
#
# Builds bench/main.cpp from the WORKING TREE twice, once against each side's
# include/, so both sides run the identical scenarios; only the library differs.
# Runs the two binaries interleaved (A B A B ...) so drift in machine load hits
# both alike, then prints the median of each benchmark and the change.
#
# Usage:
#   scripts/bench_compare.sh [-r ROUNDS] [-f FILTER] [-c CXX] BASE [HEAD]
#     BASE     git ref to compare against (e.g. main, a tag, a commit)
#     HEAD     git ref to compare; omit for the working tree (uncommitted edits)
#     -r N     rounds per side (default 5); medians of N runs are reported
#     -f TEXT  only scenarios whose name contains TEXT, as `hop_bench TEXT`
#              (e.g. "narrow_phase", "stress fixed16")
#     -c CXX   compiler (default: $CXX, else c++); try both g++ and clang++,
#              as codegen regressions can show on one and not the other
#
# Example: did this branch slow anything down against main?
#   scripts/bench_compare.sh main
#
# Treat moves under ~5% as noise unless they repeat. The bench needs to compile
# against BASE's headers too; for a ref older than a bench API change, check that
# ref out and compare from there instead.

set -euo pipefail

ROUNDS=5
FILTER=""
CXX_BIN="${CXX:-c++}"
while getopts "r:f:c:h" opt; do
	case "$opt" in
	r) ROUNDS="$OPTARG" ;;
	f) FILTER="$OPTARG" ;;
	c) CXX_BIN="$OPTARG" ;;
	*) sed -n '2,25p' "$0"; exit 1 ;;
	esac
done
shift $((OPTIND - 1))
[ $# -ge 1 ] || { sed -n '2,25p' "$0"; exit 1; }
BASE_REF="$1"
HEAD_REF="${2:-}"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="$REPO_ROOT/build-bench-compare"
mkdir -p "$WORK"
OUT="$(mktemp -d "$WORK/run.XXXXXX")"

# Pin to one core where we can (Linux); macOS has no taskset.
PIN=()
if command -v taskset >/dev/null 2>&1; then PIN=(taskset -c 1); fi

headers_for() { # ref dest -> extracts ref's include/ into dest
	mkdir -p "$2"
	git -C "$REPO_ROOT" archive "$1" include | tar -x -C "$2"
}

build() { # include_dir output
	"$CXX_BIN" -std=c++17 -O2 -DNDEBUG -I"$1" "$REPO_ROOT/bench/main.cpp" -o "$2"
}

BASE_LABEL="$(git -C "$REPO_ROOT" rev-parse --short "$BASE_REF")"
echo ">> building base: $BASE_REF ($BASE_LABEL) with $CXX_BIN"
headers_for "$BASE_REF" "$OUT/base"
build "$OUT/base/include" "$OUT/bench_base"

if [ -n "$HEAD_REF" ]; then
	HEAD_LABEL="$(git -C "$REPO_ROOT" rev-parse --short "$HEAD_REF")"
	echo ">> building head: $HEAD_REF ($HEAD_LABEL)"
	headers_for "$HEAD_REF" "$OUT/head"
	build "$OUT/head/include" "$OUT/bench_head"
else
	HEAD_LABEL="worktree"
	echo ">> building head: working tree"
	build "$REPO_ROOT/include" "$OUT/bench_head"
fi

echo ">> running $ROUNDS rounds per side, interleaved${FILTER:+ (filter: $FILTER)}"
for i in $(seq 1 "$ROUNDS"); do
	printf '   round %d/%d\r' "$i" "$ROUNDS"
	"${PIN[@]}" "$OUT/bench_base" "$FILTER" >>"$OUT/base.txt"
	"${PIN[@]}" "$OUT/bench_head" "$FILTER" >>"$OUT/head.txt"
done
echo

# Median per benchmark, keyed "[section] name", in first-seen order.
awk -v base_label="$BASE_LABEL" -v head_label="$HEAD_LABEL" '
	function median(key, side,   n, i, j, t, v) {
		n = cnt[side, key]
		for (i = 1; i <= n; i++) v[i] = val[side, key, i]
		for (i = 2; i <= n; i++) { t = v[i]; for (j = i - 1; j >= 1 && v[j] > t; j--) v[j + 1] = v[j]; v[j + 1] = t }
		return n % 2 ? v[(n + 1) / 2] : (v[n / 2] + v[n / 2 + 1]) / 2
	}
	FNR == 1 { side = (FILENAME ~ /base\.txt$/) ? "base" : "head" }
	/^\[/ { section = $0; next }
	/ ns\/op/ {
		line = $0
		sub(/ ns\/op.*/, "", line)
		ns = line; sub(/.* /, "", ns)
		name = line; sub(/[ \t]+[0-9.]+$/, "", name); sub(/^[ \t]+/, "", name)
		key = section " " name
		if (!(key in seen)) { seen[key] = 1; order[++nkeys] = key }
		val[side, key, ++cnt[side, key]] = ns
	}
	END {
		printf "\n%-62s %12s %12s %8s\n", "benchmark (median ns/op)", base_label, head_label, "change"
		for (k = 1; k <= nkeys; k++) {
			key = order[k]
			if (!cnt["base", key] || !cnt["head", key]) continue
			b = median(key, "base"); h = median(key, "head")
			printf "%-62s %12.1f %12.1f %+7.1f%%\n", substr(key, 1, 62), b, h, 100 * (h / b - 1)
		}
	}
' "$OUT/base.txt" "$OUT/head.txt"

echo
echo "raw runs: $OUT/{base,head}.txt"
