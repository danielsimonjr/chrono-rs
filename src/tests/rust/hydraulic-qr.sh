#!/usr/bin/env bash
# bash hydraulic-qr.sh BUILD OUT
# Full ChSolverSparseQR matrices and right hand sides of five assemblies.
set -euo pipefail
exec bash "$(dirname "$0")/hydraulic-crane.sh" "$1" "$2" --descriptor
