#!/usr/bin/env bash
# Usage: bash solver-admm.sh BUILD OUT
set -euo pipefail
exec bash "$(dirname "$0")/solver-stack.sh" "${1:?build directory}" "${2:?output directory}" admm
