#!/bin/sh
# From the workspace root, check the module produced by package.sh --runtime.
set -eu
runtime=${1:-dist-runtime}
wasm=$runtime/chrono_rs.wasm

node rust/check-parity.mjs
node rust/tests/runtime.mjs "$runtime"
node rust/web/test.mjs "$wasm"
# The planted-defect module proves that the fuzz detects a trap, a hang and memory growth.
node rust/tests/boundary_fuzz.mjs --selftest
for suite in rust/tests/*.mjs; do
    case "$suite" in
        rust/tests/runtime.mjs) continue ;;
        # These need the native checkpoint fixtures generated separately.
        rust/tests/checkpoint.mjs|rust/tests/grains.mjs) continue ;;
    esac
    node "$suite" "$wasm"
done
