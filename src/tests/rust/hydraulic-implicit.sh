#!/usr/bin/env bash
# bash hydraulic-implicit.sh BUILD OUT
# Evolve the spool, oil pressures and rigid motion together. Record the
# number of accepted Euler corrections in the last field.
set -euo pipefail
exec bash "$(dirname "$0")/hydraulic-applied.sh" "$1" "$2" --implicit
