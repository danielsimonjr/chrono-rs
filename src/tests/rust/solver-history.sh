#!/usr/bin/env bash
# Record both Chrono ADMM histories and verify each resulting descriptor.
set -euo pipefail
exec bash "$(dirname "$0")/solver-remap.sh" "$1" "$2" --history
