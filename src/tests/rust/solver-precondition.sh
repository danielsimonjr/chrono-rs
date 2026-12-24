#!/usr/bin/env bash
# Compare the same offset joint and include two unequal, compliant contacts.
set -euo pipefail
exec bash "$(dirname "$0")/solver-mixed.sh" "$1" "$2" --precondition
