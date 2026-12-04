#!/bin/bash
# Build web/lab.js + web/lab.wasm (the scalar lab, web/lab.html) with emscripten.
# Usage: ./web/build_lab.sh   (needs em++ on PATH: source emsdk_env.sh first)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
em++ -std=c++17 -O2 -I"$ROOT/include" -I"$ROOT/examples" "$ROOT/web/lab_bindings.cpp" \
    --bind -sWASM=1 -sALLOW_MEMORY_GROWTH=1 -sMODULARIZE=1 -sEXPORT_NAME=createLab -sENVIRONMENT=web \
    -o "$ROOT/web/lab.js"
echo "built $ROOT/web/lab.js ($(du -h "$ROOT/web/lab.wasm" | cut -f1) wasm)"
