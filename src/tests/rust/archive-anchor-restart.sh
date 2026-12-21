#!/usr/bin/env bash
# Usage: bash archive-anchor-restart.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# Reuse the archive-angle C++ generator with both local motor anchors
# displaced. Save at step 112 and compare steps 113..124 with cpp.csv.
set -euo pipefail
exec bash "$(dirname "$0")/archive-restart.sh" --anchors "$@"
