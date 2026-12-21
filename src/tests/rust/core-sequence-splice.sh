#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-sequence-splice.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: phase, count, index, declared start, clamp, start, end, width,
# weight, c0, c1, c2, fillet, Iy, Iydt, Iydtdt, x, value, d1, d2, d3, weight(x).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-sequence-splice.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/sequence.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionFillet3.h"
// Already registered by the shared library.
#undef CH_FACTORY_REGISTER
#define CH_FACTORY_REGISTER(classname)
#include "chrono/functions/ChFunctionFillet3.cpp"
#include "chrono/functions/ChFunctionSequence.cpp"

using namespace chrono;
void record(ChFunctionSequence& seq, int phase) {
    int count = int(seq.GetFunctions().size());
    for (int i = 0; i < count; ++i) {
        // Positive GetNode positions in this implementation are one-based.
        auto n = seq.GetNode(i + 1);
        auto fx = seq.GetFunction(i + 1);
        if (!n || n->fx != fx || seq.GetWidth(i + 1) != n->duration)
            throw std::runtime_error("Inconsistent sequence node");
        bool fillet = bool(std::dynamic_pointer_cast<ChFunctionFillet3>(fx));
        for (double x : {n->t_start - .25, n->t_start, n->t_start + .5*n->duration, n->t_end}) {
            std::cout << phase << ',' << count << ',' << i << ',' << seq.GetStartArg() << ',' << seq.IsClamped()
                      << ',' << n->t_start << ',' << n->t_end << ',' << seq.GetWidth(i + 1) << ',' << n->weight
                      << ',' << n->y_cont << ',' << n->ydt_cont << ',' << n->ydtdt_cont << ',' << fillet;
            for (double v : {n->Iy, n->Iydt, n->Iydtdt, x, seq.GetVal(x), seq.GetDer(x),
                             seq.GetDer2(x), seq.GetDer3(x), seq.GetWeight(x)}) {
                if (!std::isfinite(v))
                    throw std::runtime_error("Non-finite sequence record");
                std::cout << ',' << v;
            }
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    ChFunctionSequence seq;
    seq.SetStartArg(-2.5);
    seq.SetClamped(true);
    auto a = std::make_shared<ChFunctionPoly>();
    auto b = std::make_shared<ChFunctionPoly>();
    a->SetCoefficients({2., -1., .5});
    b->SetCoefficients({-3., 2., -1.});
    seq.InsertFunct(a, 1., .5);
    record(seq, 0);
    seq.InsertFunct(b, .5, -1., true, true, true);
    record(seq, 1);
    seq.InsertFunct(std::make_shared<ChFunctionFillet3>(), .75, 2., false, false, false, 1);
    record(seq, 2);
    seq.InsertFunct(std::make_shared<ChFunctionFillet3>(), 1., 3., false, false, false, 1);
    record(seq, 3);
    seq.InsertFunct(b, .25, 4., false, true, false, 0);
    record(seq, 4);
    seq.SetStartArg(-1.25);
    seq.RemoveFunct(0);  // no Setup, first active window still offset
    record(seq, 5);
    seq.RemoveFunct(-1); // no Setup, last cubic still targets b
    record(seq, 6);
    seq.InsertFunct(b, .5, -1., true, true, true);
    record(seq, 7);
    seq.RemoveFunct(2);  // interior positions are one-based on removal
    record(seq, 8);
    seq.RemoveFunct(-1);
    record(seq, 9);
    seq.Setup();
    record(seq, 10);
    seq.RemoveFunct(0);
    record(seq, 11);
    seq.Setup();
    record(seq, 12);
    seq.InsertFunct(b, .5, -1., true, true, true, 0);
    record(seq, 13);
    seq.InsertFunct(b, .5, -1., true, true, true);
    record(seq, 14);
}
CPP
# Fillet3::Setup writes only the nonzero entries of its Eigen system.
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/sequence.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/sequence"
"$tmp/sequence" > "$out/cpp.csv"
