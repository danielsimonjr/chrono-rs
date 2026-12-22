#!/bin/sh
# From the workspace root: build the relay and the module, assemble the pages and
# run the browser test (two Chrome pages over the relay and over WebRTC).
# Needs Playwright (resolvable by node, for example through NODE_PATH) and a
# Chromium or Chrome binary in CHROMIUM_PATH.
# Usage: sh rust/tests/net-browser.sh [folder for the pages, default target/net-browser]
set -eu
work=${1:-target/net-browser}
cargo build --locked --example net_relay
cargo build --locked --lib --target wasm32-unknown-unknown
mkdir -p "$work"
for file in chrono.mjs chrono-net.mjs loads.mjs image.mjs; do
    cp "rust/web/$file" "$work/$file"
done
cp target/wasm32-unknown-unknown/debug/chrono_rs.wasm "$work/chrono_rs.wasm"
relay=target/debug/examples/net_relay
if [ -f "$relay.exe" ]; then relay=$relay.exe; fi
node rust/tests/net-browser.cjs "$work" "$relay"
