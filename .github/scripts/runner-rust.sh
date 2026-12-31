#!/usr/bin/env bash
# Concurrent workers may share HOME. Keep downloads, installations and
# rollbacks in the worker's workspace, outside the checkout and its cleanup.
set -euo pipefail

cd "$GITHUB_WORKSPACE"
export RUSTUP_HOME="${RUNNER_WORKSPACE:?}/.chrono-rustup"
# Use the channel, components and targets pinned in rust-toolchain.toml.
rustup toolchain install --no-self-update --no-update
printf 'RUSTUP_HOME=%s\n' "$RUSTUP_HOME" >> "$GITHUB_ENV"
