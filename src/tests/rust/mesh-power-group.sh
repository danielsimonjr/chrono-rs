#!/usr/bin/env bash
# bash mesh-power-group.sh BUILD OUT
# Two spinning tips and a shared moving plate. Toggle live collision masks.
set -euo pipefail
exec bash "$(dirname "$0")/mesh-power.sh" "$1" "$2" --group
