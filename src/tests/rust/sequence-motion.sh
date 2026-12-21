#!/usr/bin/env bash
# Usage: bash src/tests/rust/sequence-motion.sh BUILD OUT [REWRITTEN_JSON]
# cpp.csv: phase, t, start and three end times, y,d1,d2,d3,weight, then
# signed quaternion, local angular velocity and acceleration per command.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/motion.cpp" <<'CPP'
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
    if (argc == 3) {
        auto seq = std::make_shared<ChFunctionSequence>();
        seq->SetStartArg(-.5);
        seq->SetClamped(true);
        auto ramp = std::make_shared<ChFunctionRamp>(1.25, -2.);
        auto square = std::make_shared<ChFunctionOperator>();
        square->SetOperationType(ChFunctionOperator::MUL);
        square->SetFirstOperandFunction(ramp);
        square->SetSecondOperandFunction(ramp);
        seq->InsertFunct(square, 1., .5);
        seq->InsertFunct(ramp, .5, 2., true, true, true);
        seq->InsertFunct(square, 1., -1., true, true, true);
        Commands commands;
        for (const auto& axis : {VECT_Z, ChVector3d(.6, -.8, 0)}) {
            auto cmd = std::make_shared<ChFunctionRotationAxis>();
            cmd->SetAxis(axis);
            cmd->SetFunctionAngle(seq);
            commands.push_back(cmd);
        }
        Save(argv[1], commands);
    }
    auto commands = Read(argv[1]);
    for (int phase = 0; phase < (argc == 3 ? 4 : 1); ++phase) {
        if (phase == 3) {
            Save(argv[2], commands);
            commands = Read(argv[2]);
        }
        if (commands.size() != 2 || commands[0]->GetFunctionAngle() != commands[1]->GetFunctionAngle())
            return 1;
        auto seq = std::dynamic_pointer_cast<ChFunctionSequence>(commands[1]->GetFunctionAngle());
        if (!seq || seq->GetFunction(1) != seq->GetFunction(3))
            return 1;
        auto square = std::dynamic_pointer_cast<ChFunctionOperator>(seq->GetFunction(1));
        auto ramp = std::dynamic_pointer_cast<ChFunctionRamp>(seq->GetFunction(2));
        if (!square || !ramp || square->GetFirstOperandFunction() != ramp || square->GetSecondOperandFunction() != ramp)
            return 1;
        if (phase == 1)
            ramp->SetAngularCoeff(3.25);
        if (phase == 2) {
            seq->GetNode(2)->SetDuration(.75);
            seq->Setup();
        }
        for (double t : {-.75, -.5, -.125, .499998, .5, .75, .999998, 1., 1.249998, 1.25, 1.5, 1.999998, 2., 2.249998, 2.25, 3.}) {
            std::cout << phase << ',' << t << ',' << seq->GetStartArg();
            for (const auto& node : seq->GetFunctions())
                std::cout << ',' << node.t_end;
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
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/motion.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/motion"
"$out/motion" "$out/commands.json" "$out/edited.json" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//g' "$out/commands.json" "$out/edited.json"
if [[ $# -gt 2 ]]; then
    "$out/motion" "$3" > "$out/reloaded.csv"
    cmp <(tail -16 "$out/cpp.csv" | cut -d, -f2-) <(cut -d, -f2- "$out/reloaded.csv")
fi
