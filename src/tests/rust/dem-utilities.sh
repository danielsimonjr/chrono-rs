#!/usr/bin/env bash
# Host reference for the helpers of chrono_dem/utils/ChDemUtilities.h. The
# header is plain C++: the generator includes it as it is and compiles it
# with g++.
# Run: dem-utilities.sh BUILD OUT   (BUILD is unused)
# Rows: 0, Y1, Y2, nu1, nu2, E_eff, G_eff of materialPropertyCombine; or
# 1, a byte count, then the text of pretty_format_bytes as numbers: the
# printed value, the number of characters that print it and the unit
# (0 B, 1 KiB, 2 MiB, 3 GiB).
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-utilities.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include <sstream>
#include <string>
#include "chrono_dem/utils/ChDemUtilities.h"
size_t gran_approx_bytes_used = 0;
static void put(unsigned long long b) {
    const std::string text = pretty_format_bytes((size_t)b);
    const size_t space = text.find(' ');
    const std::string number = text.substr(0, space), unit = text.substr(space + 1);
    const int code = unit == "B" ? 0 : unit == "KiB" ? 1 : unit == "MiB" ? 2 : 3;
    std::printf("1,%llu,%s,%zu,%d\n", b, number.c_str(), number.size(), code);
}
int main() {
    const double moduli[] = {1e3, 2.4e3, 7e7, 2e11};
    const double ratios[] = {-0.9, 0, 0.25, 0.3, 0.49};
    for (double y1 : moduli)
        for (double y2 : moduli)
            for (double nu1 : ratios)
                for (double nu2 : ratios) {
                    double e, g;
                    materialPropertyCombine(y1, y2, nu1, nu2, e, g);
                    std::printf("0,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", y1, y2, nu1, nu2, e, g);
                }
    const unsigned long long counts[] = {0, 1, 1023, 1024, 1025, 1536, 10000, 1048575, 1048576, 1048577, 123456789,
                                         1073741824, 1073741825, 1500000000, 3221225472ull, 1099511627776ull,
                                         123456789012345ull, 18446744073709551615ull};
    for (unsigned long long b : counts) put(b);
    for (int k = 0; k < 40; k++) {
        unsigned long long b = 1ull << k;
        b += b / 3;
        put(b);
    }
}
CPP
g++ -std=c++17 -O1 -I"$root/src" "$tmp/reference.cpp" -o "$tmp/reference"
"$tmp/reference" | awk '!seen[$0]++' > "$out/dem-utilities.csv"
