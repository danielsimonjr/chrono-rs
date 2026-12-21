#!/bin/sh
# From the workspace root, check the module produced by package.sh --runtime.
set -eu
runtime=${1:-dist-runtime}
wasm=$runtime/chrono_rs.wasm

node rust/check-parity.mjs
node rust/tests/runtime.mjs "$runtime"
node rust/web/test.mjs "$wasm"
for suite in rust/tests/*.mjs; do
    case "$suite" in
        rust/tests/runtime.mjs) continue ;;
        # These need the native checkpoint fixtures generated separately.
        rust/tests/checkpoint.mjs|rust/tests/grains.mjs) continue ;;
    esac
    node "$suite" "$wasm"
done
