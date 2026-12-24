#!/usr/bin/env bash
# Compare three ADMM penalty adjustment policies on coupled mass blocks.
set -euo pipefail
exec bash "$(dirname "$0")/solver-mixed.sh" "$1" "$2" --steps
