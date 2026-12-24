#!/usr/bin/env bash
# Usage: bash rust/bindings/checkpoint-exchange.sh LIBRARY WASM [CONSUMER [ARGS...]]
# Optional final consumer examples: compiled mesh_vertex_spin test, or
# mono /path/to/TestMesh.exe rust/tests (with native library on its search path).
# The Python and Wasm tests each compare against the C++ mesh-vertex-spin traces.
set -euo pipefail
library=${1:?Provide the native shared library}
wasm=${2:?Provide the Wasm module}
shift 2
root=$(cd "$(dirname "$0")/../.." && pwd)
exchange=$(mktemp -d "${TMPDIR:-/tmp}/checkpoint-exchange.XXXXXXXX")
trap 'rm -rf "$exchange"' EXIT
unset CHRONO_RIGID_RESUME CHRONO_RIGID_TRANSFER
python_replay() {
    python3 -B "$root/rust/bindings/test_mesh.py" "$library" "$root/rust/tests"
}
CHRONO_RIGID_TRANSFER="$exchange" python_replay
CHRONO_RIGID_TRANSFER="$exchange" node "$root/rust/tests/mesh_vertex_spin.mjs" "$wasm"
export CHRONO_RIGID_RESUME="$exchange"
python_replay
if (( $# )); then
    "$@"
fi
echo "12 mesh contact trajectories passed Python → Wasm → native checkpoint replay."
