#!/usr/bin/env bash
# Usage: bash core-checkpoint.sh BUILD OUT [chrono_rs.wasm]
# With Wasm, run C++ Save -> Wasm read/write -> C++ Load and compare all fields.
# cpp.txt trims only ChWriterCSV's trailing spaces. cpp.csv contains one row per
# body: time, position, rotation, linear velocity, quaternion derivative, world
# spin, local spin. The first two rows also include shaft position and speed.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-checkpoint.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChShaft.h"
#include <fstream>
#include <iomanip>

using namespace chrono;
using List = ChAssembly::Components;

List components() {
    List items;
    for (int i = 0; i < 4; ++i)
        items.bodies.push_back(std::make_shared<ChBody>());
    for (int i = 0; i < 2; ++i)
        items.shafts.push_back(std::make_shared<ChShaft>());
    return items;
}

void save(const char* path) {
    auto items = components();
    for (int i = 0; i < 4; ++i) {
        auto& body = items.bodies[i];
        body->SetPos({-.25 + i, i * 1e-10, i * 1e17});
        body->SetPosDt({3.25 * i, 1. / (i+1), -9.5});
        if (i == 0)
            continue;  // identity and zero spin
        ChQuaterniond q(i - 2., 3., -1., i * .25);
        q.Normalize();
        body->SetRot(q);
        if (i == 1)
            body->SetAngVelLocal({.25, 1.75, -3.125});
        else
            body->SetAngVelParent({-2.75, 0.25 * i, 1. / 3});
    }
    items.shafts[0]->SetPos(12.5);
    items.shafts[0]->SetPosDt(-3.75);
    items.shafts[1]->SetPos(-8.25);
    items.shafts[1]->SetPosDt(1. / 7);
    ChCheckpointASCII writer(ChCheckpoint::Type::COMPONENT);
    writer.Save(1. / 3, items);
    writer.WriteFile(path);
}

int main(int argc, char** argv) {
    if (argc == 3)
        save(argv[1]);
    auto items = components();
    ChCheckpointASCII reader(ChCheckpoint::Type::COMPONENT);
    reader.ReadFile(argv[1]);
    double time;
    reader.Load(time, items);
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
    auto xyz = [&](const ChVector3d& v) { out << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [&](const ChQuaterniond& q) { out << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (size_t i = 0; i < items.bodies.size(); ++i) {
        auto& body = items.bodies[i];
        out << time;
        xyz(body->GetPos());
        quat(body->GetRot());
        xyz(body->GetPosDt());
        quat(body->GetRotDt());
        xyz(body->GetAngVelParent());
        xyz(body->GetAngVelLocal());
        if (i < items.shafts.size())
            out << ',' << items.shafts[i]->GetPos() << ',' << items.shafts[i]->GetPosDt();
        out << '\n';
    }
    return out ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp/original.txt" "$out/cpp.csv"
sed 's/ *$//' "$tmp/original.txt" > "$out/cpp.txt"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/core_checkpoint.mjs" "$3" "$tmp/original.txt" "$tmp/roundtrip.txt"
    "$tmp/reference" "$tmp/roundtrip.txt" "$tmp/roundtrip.csv" load
    cmp "$out/cpp.csv" "$tmp/roundtrip.csv"
fi
