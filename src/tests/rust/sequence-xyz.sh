#!/usr/bin/env bash
# Usage: bash sequence-xyz.sh BUILD OUT [chrono_rs.wasm | JSON_DIRECTORY]
# cpp.csv rows are phase, t, start and three end times, value, d1, d2, d3,
# weight, XYZ position/velocity/acceleration per position command (3), then
# WXYZ and local angular velocity/acceleration per rotation command (2).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sequence-xyz.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRotationAxis.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;
using XYZ = ChFunctionPositionXYZFunctions;
using Axis = ChFunctionRotationAxis;

struct Graph {
    std::vector<std::shared_ptr<XYZ>> positions;
    std::vector<std::shared_ptr<Axis>> commands;

    void Save(const char* path) {
        std::ofstream out(path);
        out.exceptions(std::ios::failbit | std::ios::badbit);
        ChArchiveOutJSON archive(out);
        archive << CHNVP(positions) << CHNVP(commands);
    }
    void Load(const char* path) {
        std::ifstream in(path);
        if (!in) throw std::runtime_error("missing JSON");
        ChArchiveInJSON archive(in);
        archive >> CHNVP(positions) >> CHNVP(commands);
    }
};

Graph Make() {
    auto seq = std::make_shared<ChFunctionSequence>();
    seq->SetStartArg(-.5);
    seq->SetClamped(true);
    auto ramp = std::make_shared<ChFunctionRamp>(-.375, 1.25);
    auto square = std::make_shared<ChFunctionOperator>();
    square->SetOperationType(ChFunctionOperator::MUL);
    square->SetFirstOperandFunction(ramp);
    square->SetSecondOperandFunction(ramp);
    seq->InsertFunct(square, 1., .5);
    seq->InsertFunct(ramp, .5, 2., true, true, true);
    seq->InsertFunct(square, 1., -1., true, true, true);
    auto a = std::make_shared<XYZ>();
    auto b = std::make_shared<XYZ>();
    a->SetFunctionX(seq);
    a->SetFunctionY(ramp);
    a->SetFunctionZ(square);
    b->SetFunctionX(square);
    b->SetFunctionY(seq);
    b->SetFunctionZ(ramp);
    Graph graph;
    graph.positions = {a, b, a};
    for (const auto& axis : {VECT_X, ChVector3d(0, .6, -.8)}) {
        auto cmd = std::make_shared<Axis>();
        cmd->SetAxis(axis);
        cmd->SetFunctionAngle(seq);
        graph.commands.push_back(cmd);
    }
    return graph;
}

void Print(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void Trace(Graph& graph, int phase) {
    auto& p = graph.positions;
    auto& r = graph.commands;
    if (p.size() != 3 || r.size() != 2 || !p[0] || !p[1] || p[0] != p[2] || !r[0] || !r[1])
        throw std::runtime_error("command identity");
    auto seq = std::dynamic_pointer_cast<ChFunctionSequence>(p[0]->GetFunctionX());
    auto ramp = std::dynamic_pointer_cast<ChFunctionRamp>(p[0]->GetFunctionY());
    auto square = std::dynamic_pointer_cast<ChFunctionOperator>(p[0]->GetFunctionZ());
    if (!seq || !square || !ramp || seq->GetFunction(1) != square || seq->GetFunction(3) != square ||
        seq->GetFunction(2) != ramp || square->GetFirstOperandFunction() != ramp ||
        square->GetSecondOperandFunction() != ramp || r[0]->GetFunctionAngle() != seq ||
        r[1]->GetFunctionAngle() != seq || p[1]->GetFunctionX() != square ||
        p[1]->GetFunctionY() != seq || p[1]->GetFunctionZ() != ramp)
        throw std::runtime_error("lost scalar alias");

    if (phase == 1) ramp->SetAngularCoeff(-.75);
    if (phase == 2) seq->Setup();
    if (phase == 3) {
        seq->GetNode(2)->SetDuration(.75);
        seq->Setup();
    }
    for (double t : {-.75, -.5, -.125, .499998, .5, .75, .999998, 1., 1.249998,
                     1.25, 1.5, 1.999998, 2., 2.249998, 2.25, 3.}) {
        std::cout << phase << ',' << t << ',' << seq->GetStartArg();
        for (const auto& node : seq->GetFunctions()) std::cout << ',' << node.t_end;
        std::cout << ',' << seq->GetVal(t) << ',' << seq->GetDer(t) << ',' << seq->GetDer2(t)
                  << ',' << seq->GetDer3(t) << ',' << seq->GetWeight(t);
        for (const auto& pos : p) {
            Print(pos->GetPos(t));
            Print(pos->GetLinVel(t));
            Print(pos->GetLinAcc(t));
        }
        for (const auto& cmd : r) {
            auto q = cmd->GetQuat(t);
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            Print(cmd->GetAngVel(t));
            Print(cmd->GetAngAcc(t));
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc == 3) {
        auto graph = Make();
        graph.Save(argv[1]);
        for (int i = 0; i < 4; ++i) Trace(graph, i);
        graph.Save(argv[2]);
    } else if (argc == 2) {
        Graph graph;
        graph.Load(argv[1]);
        Trace(graph, 4);
    } else {
        return 1;
    }
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"

"$tmp/reference" "$out/sequence-xyz.json" "$out/edited.json" > "$out/cpp.csv"
sed -i 's/[[:blank:]]*$//' "$out/sequence-xyz.json" "$out/edited.json"
# ChFunctionPositionXYZFunctions::ArchiveOut writes only its parent version.
# ArchiveIn explicitly requests the concrete version too. Keep the generated
# fixture untouched and add that one missing tag for an independent C++ reload.
awk '/"_version_N6chrono18ChFunctionPositionE"/ {print "\"_version_ChFunctionPositionXYZFunctions\": 0,"} {print}' \
    "$out/edited.json" > "$tmp/patched.json"
"$tmp/reference" "$tmp/patched.json" >> "$out/cpp.csv"
awk -F, 'NF != 58 || tolower($0) ~ /nan|inf/ { exit 1 } END { if (NR != 80) exit 1 }' "$out/cpp.csv"
# A reference program built for Windows writes CR LF on some lines, so compare without the CR.
cmp <(sed -n '49,64p' "$out/cpp.csv" | tr -d '\r' | cut -d, -f2-) <(tail -16 "$out/cpp.csv" | tr -d '\r' | cut -d, -f2-)
if [[ -n ${3:-} ]]; then
    if [[ -d $3 ]]; then
        rewritten=$(realpath "$3")
    else
        rewritten="$out/roundtrip"
        mkdir -p "$rewritten"
        node "$(dirname "$0")/../../../rust/tests/sequence_xyz.mjs" "$3" "$out" "$rewritten"
    fi
    "$tmp/reference" "$rewritten/sequence-xyz.json" > "$out/reloaded.csv"
    "$tmp/reference" "$rewritten/edited.json" >> "$out/reloaded.csv"
    cmp <(sed -n '1,16p;65,80p' "$out/cpp.csv" | tr -d '\r' | cut -d, -f2-) <(tr -d '\r' < "$out/reloaded.csv" | cut -d, -f2-)
fi
