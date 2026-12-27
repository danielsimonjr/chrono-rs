#!/bin/sh
# From the workspace root, check the module produced by package.sh --runtime.
exec node rust/check-wasm.mjs "$@"
