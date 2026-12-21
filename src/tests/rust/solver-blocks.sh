#!/usr/bin/env bash
# Offset joint and optional contact between bodies with coupled inertia.
set -euo pipefail
exec bash "$(dirname "$0")/solver-mixed.sh" "$1" "$2" --blocks
