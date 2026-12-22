#!/usr/bin/env bash
# bash hydraulic-crane-linearized.sh BUILD OUT
# Linearized crane runs and a closed-valve payload recovery case.
set -euo pipefail
exec bash "$(dirname "$0")/hydraulic-crane.sh" "$1" "$2" --linearized
