#!/usr/bin/env bash
# Usage: bash sequence-edit.sh BUILD OUT [REWRITTEN_JSON]
# cpp.csv: phase (restored, edited, setup), time, value, d1, d2, d3, weight
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/sequence.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;

int main(int argc, char** argv) {
    if (argc == 2) {
        ChFunctionSequence sequence;
        sequence.SetStartArg(-.5);
        sequence.SetClamped(true);
        auto ramp = std::make_shared<ChFunctionRamp>(1.25, -2.);
        sequence.InsertFunct(ramp, 1., .5);
        sequence.InsertFunct(std::make_shared<ChFunctionSine>(.75, .25, .5, -.125), .5, 2., true, true, true);
        sequence.InsertFunct(ramp, 1., -1., true, true, true);
        std::ofstream out(argv[1]);
        ChArchiveOutJSON archive(out);
        archive << CHNVP(sequence);
    }
    ChFunctionSequence sequence;
    std::ifstream in(argv[argc - 1]);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sequence);
    auto ramp = std::dynamic_pointer_cast<ChFunctionRamp>(sequence.GetFunction(1));
    if (!ramp || ramp != sequence.GetFunction(3))
        return 1;
    std::cout << std::setprecision(17);
    for (int phase = 0; phase < 3; ++phase) {
        if (phase == 1)
            ramp->SetAngularCoeff(3.25);
        if (phase == 2)
            sequence.Setup();
        for (double x : {-.75, -.500002, -.5, -.499998, 0., .499998, .5, .500002, .75, .999998,
                         1., 1.000002, 1.5, 1.999998, 2., 2.000002, 3.}) {
            std::cout << phase << ',' << x << ',' << sequence.GetVal(x) << ',' << sequence.GetDer(x)
                      << ',' << sequence.GetDer2(x) << ',' << sequence.GetDer3(x)
                      << ',' << sequence.GetWeight(x) << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/sequence.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/sequence"
"$out/sequence" "$out/sequence.json" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//g' "$out/sequence.json"
if [[ $# -gt 2 ]]; then
    "$out/sequence" - "$3" > "$out/rewritten.csv"
    cmp "$out/cpp.csv" "$out/rewritten.csv"
fi
