#!/usr/bin/env bash
# Usage: bash solver-apgd-archive.sh BUILD OUT [REWRITTEN_DIR]
# APGD inherits ChIterativeSolverVI's archive methods.
set -euo pipefail
SOLVER_ARCHIVE=APGD exec bash "$(dirname "$0")/solver-archive.sh" "$@"
