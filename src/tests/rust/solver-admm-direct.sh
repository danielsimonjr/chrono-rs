#!/usr/bin/env bash
# ChSolverADMM with ChSolverSparseLU and ChSolverSparseQR as its direct solver.
# Usage: bash solver-admm-direct.sh BUILD OUT
set -euo pipefail
exec bash "$(dirname "$0")/solver-stack.sh" "${1:?build directory}" "${2:?output directory}" admm-direct
