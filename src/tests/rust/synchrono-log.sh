#!/usr/bin/env bash
# Usage: bash synchrono-log.sh BUILD OUT
# The prefix that SynLog() writes before the text, captured from std::cout:
# none before SetLogNodeID, then "[id]:\t" for each id set (SynLog.cpp).
# OUT/synchrono-log.csv: case, the node id set (-2 for none), then the bytes of
# the prefix as decimal codes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-log.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/log.cpp" <<'CPP'
#include "chrono_synchrono/utils/SynLog.cpp"
#include <cstdio>
#include <sstream>
using namespace chrono::synchrono;

void row(int c, int id) {
    std::ostringstream captured;
    auto* old = std::cout.rdbuf(captured.rdbuf());
    SynLog() << "";
    std::cout.rdbuf(old);
    std::printf("%d,%d", c, id);
    for (unsigned char b : captured.str()) std::printf(",%d", int(b));
    std::printf("\n");
}

int main() {
    row(0, -2);
    const int ids[] = {3, -1, 0, 12345, 2147483647};
    int c = 1;
    for (int id : ids) {
        SetLogNodeID(id);
        row(c++, id);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DSYN_API_COMPILE -I"$root/src" -I"$build" "$tmp/log.cpp" -o "$tmp/log"
"$tmp/log" > "$out/synchrono-log.csv"
