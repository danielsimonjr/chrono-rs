#!/usr/bin/env bash
# Usage: bash sequence-splice.sh BUILD OUT [WASM]
# Output: phase, t, declared start, count, 4*(is_square, start, end)
# padded with zeros, angle derivatives 0..3, weight, then two rotations
# (signed WXYZ, local angular velocity and acceleration).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/splice.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationAxis.h"
#include "chrono/serialization/ChArchiveJSON.h"
using namespace chrono;
using Commands = std::vector<std::shared_ptr<ChFunctionRotationAxis>>;

void Save(const char* path, Commands& commands) {
    std::ofstream out(path);
    ChArchiveOutJSON archive(out);
    archive << CHNVP(commands);
}

Commands Read(const char* path) {
    Commands commands;
    std::ifstream in(path);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(commands);
    return commands;
}

void Print(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    auto commands = Read(argv[1]);
    for (int phase = 0; phase < 12; ++phase) {
        if (argc == 4) {
            auto path = std::string(argv[3]) + "/" + std::to_string(phase) + ".json";
            commands = Read(path.c_str());
        } else if (phase == 2 || phase == 8 || phase == 11) {
            Save(argv[2], commands);
            commands = Read(argv[2]);
        }
        if (commands.size() != 2 || commands[0]->GetFunctionAngle() != commands[1]->GetFunctionAngle())
            return 1;
        auto seq = std::dynamic_pointer_cast<ChFunctionSequence>(commands[0]->GetFunctionAngle());
        if (!seq) return 1;
        auto& nodes = seq->GetFunctions();
        std::shared_ptr<ChFunctionRamp> ramp;
        std::shared_ptr<ChFunctionOperator> square;
        for (const auto& node : nodes) {
            if (auto op = std::dynamic_pointer_cast<ChFunctionOperator>(node.fx)) {
                if (square && op != square) return 1;
                square = op;
            } else {
                if (ramp && ramp != node.fx) return 1;
                ramp = std::dynamic_pointer_cast<ChFunctionRamp>(node.fx);
            }
        }
        if (!ramp || (square && (square->GetFirstOperandFunction() != ramp || square->GetSecondOperandFunction() != ramp)))
            return 1;
        if (argc == 3) {
            switch (phase) {
                case 1: seq->RemoveFunct(0); break;
                case 3: seq->InsertFunct(square, .25, 3., false, false, false, 0); break;
                case 4: seq->InsertFunct(ramp, .75, .25, true, true, true, 2); break;
                case 5: seq->RemoveFunct(2); break;  // one-based interior removal
                case 6: seq->InsertFunct(square, .375, 4., true, false, true, -1); break;
                case 7: ramp->SetAngularCoeff(3.25); seq->RemoveFunct(-1); break;
                case 9: seq->Setup(); break;
                case 10: seq->RemoveFunct(0); seq->RemoveFunct(-1); break;
            }
        }
        for (double t : {-.5, -.250002, -.25, .249998, .25, .499998, .5, .75, .999998, 1., 1.5, 1.875, 2., 3.}) {
            std::cout << phase << ',' << t << ',' << seq->GetStartArg() << ',' << nodes.size();
            for (const auto& node : nodes)
                std::cout << ',' << (node.fx == square) << ',' << node.t_start << ',' << node.t_end;
            for (auto i = nodes.size(); i < 4; ++i) std::cout << ",0,0,0";
            std::cout << ',' << seq->GetVal(t) << ',' << seq->GetDer(t) << ',' << seq->GetDer2(t)
                      << ',' << seq->GetDer3(t) << ',' << seq->GetWeight(t);
            for (auto& command : commands) {
                auto q = command->GetQuat(t);
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                Print(command->GetAngVel(t));
                Print(command->GetAngAcc(t));
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/splice.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/splice"
tests=$(realpath "$(dirname "$0")/../../../rust/tests")
"$out/splice" "$tests/sequence-motion.json" "$out/edited.json" > "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    mkdir -p "$out/rewritten"
    node "$tests/sequence_splice.mjs" "$3" "$out/rewritten"
    "$out/splice" "$tests/sequence-motion.json" "$out/edited.json" "$out/rewritten" > "$out/reloaded.csv"
    cmp "$out/cpp.csv" "$out/reloaded.csv"
fi
