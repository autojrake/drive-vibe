#!/usr/bin/env bash
# Builds the browser version into ./dist
# Needs: rustup target add wasm32-unknown-unknown; cargo install wasm-bindgen-cli --version 0.2.130
# Optional: wasm-opt (binaryen) on PATH, or WASM_OPT=/path/to/wasm-opt, to shrink the file by ~65%.
set -euo pipefail
cd "$(dirname "$0")"
cargo build --release --target wasm32-unknown-unknown
TARGET_DIR="${CARGO_TARGET_DIR:-target}"
rm -rf dist && mkdir -p dist
wasm-bindgen --target web --no-typescript --out-dir dist --out-name drive_vibe \
  "$TARGET_DIR/wasm32-unknown-unknown/release/drive_vibe.wasm"
WASM_OPT="${WASM_OPT:-$(command -v wasm-opt || true)}"
if [ -n "$WASM_OPT" ]; then
  "$WASM_OPT" -Os --enable-bulk-memory --enable-nontrapping-float-to-int --enable-sign-ext \
    --enable-mutable-globals --enable-reference-types --enable-multivalue --strip-debug --strip-producers \
    dist/drive_vibe_bg.wasm -o dist/drive_vibe_bg.wasm
fi
cp web/index.html dist/
[ -f web/sample.json ] && cp web/sample.json dist/
[ -f web/terrain.json ] && cp web/terrain.json dist/
echo "Built dist/. Serve it with any static server, e.g. npx http-server dist"
