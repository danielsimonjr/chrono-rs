#!/usr/bin/env bash
# Usage: bash sequence-edit.sh BUILD OUT [REWRITTEN_JSON [REWRITTEN_OPERATOR_JSON [REWRITTEN_FILLET_JSON [REFITTED_FILLET_JSON]]]]
# cpp.csv, operator.csv and fillet.csv: phase (restored, edited, setup), time, value, d1, d2, d3, weight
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
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/functions/ChFunctionFillet3.h"
// As in core-sequence.sh, compile the original fillet solver with the
// unspecified entries of its Eigen system set to zero.
#undef CH_FACTORY_REGISTER
#define CH_FACTORY_REGISTER(classname)
#include "chrono/functions/ChFunctionFillet3.cpp"
#include "chrono/functions/ChFunctionSequence.cpp"
using namespace chrono;

int main(int argc, char** argv) {
    bool fillet = std::string(argv[1]) == "fillet";
    bool nested = fillet || std::string(argv[1]) == "operator";
    if (argc == 3) {
        ChFunctionSequence sequence;
        sequence.SetStartArg(-.5);
        sequence.SetClamped(true);
        auto ramp = std::make_shared<ChFunctionRamp>(1.25, -2.);
        if (nested) {
            auto sum = std::make_shared<ChFunctionOperator>();
            sum->SetOperationType(ChFunctionOperator::ADD);
            sum->SetFirstOperandFunction(ramp);
            sum->SetSecondOperandFunction(std::make_shared<ChFunctionConst>(.375));
            auto product = std::make_shared<ChFunctionOperator>();
            product->SetOperationType(ChFunctionOperator::MUL);
            product->SetFirstOperandFunction(sum);
            product->SetSecondOperandFunction(ramp);
            sequence.InsertFunct(product, 1., .5);
            if (fillet)
                sequence.InsertFunct(std::make_shared<ChFunctionFillet3>(), .5, 2., true, true, true);
            else
                sequence.InsertFunct(ramp, .5, 2., true, true, true);
            sequence.InsertFunct(product, 1., -1., true, true, true);
        } else {
            sequence.InsertFunct(ramp, 1., .5);
            sequence.InsertFunct(std::make_shared<ChFunctionSine>(.75, .25, .5, -.125), .5, 2., true, true, true);
            sequence.InsertFunct(ramp, 1., -1., true, true, true);
        }
        std::ofstream out(argv[2]);
        ChArchiveOutJSON archive(out);
        archive << CHNVP(sequence);
    }
    ChFunctionSequence sequence;
    std::ifstream in(argv[argc - 1]);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sequence);
    auto first = sequence.GetFunction(1);
    if (first != sequence.GetFunction(3))
        return 1;
    auto ramp = std::dynamic_pointer_cast<ChFunctionRamp>(first);
    if (nested) {
        auto product = std::dynamic_pointer_cast<ChFunctionOperator>(first);
        if (!product)
            return 1;
        ramp = std::dynamic_pointer_cast<ChFunctionRamp>(product->GetSecondOperandFunction());
        auto sum = std::dynamic_pointer_cast<ChFunctionOperator>(product->GetFirstOperandFunction());
        if (!sum || sum->GetFirstOperandFunction() != ramp)
            return 1;
        if (fillet ? !std::dynamic_pointer_cast<ChFunctionFillet3>(sequence.GetFunction(2))
                   : sequence.GetFunction(2) != ramp)
            return 1;
    }
    if (!ramp)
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
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_INITIALIZE_MATRICES_BY_ZERO -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" "$out/sequence.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/sequence"
"$out/sequence" base "$out/sequence.json" > "$out/cpp.csv"
"$out/sequence" operator "$out/operator.json" > "$out/operator.csv"
"$out/sequence" fillet "$out/fillet.json" > "$out/fillet.csv"
sed -i 's/[[:space:]]*$//g' "$out/sequence.json" "$out/operator.json" "$out/fillet.json"
if [[ $# -gt 2 ]]; then
    "$out/sequence" base - "$3" > "$out/rewritten.csv"
    cmp "$out/cpp.csv" "$out/rewritten.csv"
fi
if [[ $# -gt 3 ]]; then
    "$out/sequence" operator - "$4" > "$out/rewritten-operator.csv"
    cmp "$out/operator.csv" "$out/rewritten-operator.csv"
fi
if [[ $# -gt 4 ]]; then
    "$out/sequence" fillet - "$5" > "$out/rewritten-fillet.csv"
    cmp "$out/fillet.csv" "$out/rewritten-fillet.csv"
fi

if [[ $# -gt 5 ]]; then
    # Reload the edited and refitted graph directly into C++. Phase zero
    # of the exported graph must reproduce the original final phase.
    "$out/sequence" fillet - "$6" > "$out/refitted-fillet.csv"
    cmp <(tail -17 "$out/fillet.csv" | cut -d, -f2-) <(head -17 "$out/refitted-fillet.csv" | cut -d, -f2-)
fi
