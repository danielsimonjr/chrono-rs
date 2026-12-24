#!/usr/bin/env bash
# bash hydraulic-crane-markers.sh BUILD OUT
# Displaced payload with an oblique spherical marker and clamped recovery.
set -euo pipefail
exec bash "$(dirname "$0")/hydraulic-crane.sh" "$1" "$2" --markers
