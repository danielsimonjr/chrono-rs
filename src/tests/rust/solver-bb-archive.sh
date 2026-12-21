#!/usr/bin/env bash
# Usage: bash solver-bb-archive.sh BUILD OUT [REWRITTEN_DIR]
# Reuse the mixed descriptor and C++ archive round trip from the ADMM oracle.
set -euo pipefail
SOLVER_ARCHIVE=BB exec bash "$(dirname "$0")/solver-archive.sh" "$@"
