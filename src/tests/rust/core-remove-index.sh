#!/usr/bin/env bash
# bash core-remove-index.sh BUILD OUT. ChSystem::RemoveBody at the start, the middle and the end of the body list of a
# ChSystemNSC, and ChSystem::AddBody after the removals. Six bodies with masses 1 to 6 kg are added in order; then
# RemoveBody of the first (mass 1), of the middle one of the remaining five (mass 4), of the last (mass 6), then AddBody
# of a body of mass 7 and of one of mass 8. After the set-up and after each change, one row for each body of
# ChAssembly::GetBodies: change (0 set-up, 1 start, 2 middle, 3 end, 4 and 5 added), position in GetBodies, mass (the
# identity of the body, kg), ChBody::GetIndex and GetNumBodies. No header, integers. ChSystem::AddBody gives the new
# body the list size as index (ChSystem.cpp:179), so the body of mass 8 gets index 4, the index of the body of mass 5.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-remove-index.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include <iostream>

using namespace chrono;

int main() {
    ChSystemNSC sys;
    auto print = [&](int change) {
        const auto& bodies = sys.GetBodies();
        for (size_t k = 0; k < bodies.size(); ++k)
            std::cout << change << ',' << k << ',' << bodies[k]->GetMass() << ',' << bodies[k]->GetIndex() << ','
                      << sys.GetNumBodies() << '\n';
    };
    for (int m = 1; m <= 6; ++m) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(m);
        sys.AddBody(body);
    }
    sys.Setup();
    print(0);
    sys.RemoveBody(sys.GetBodies().front());
    sys.Setup();
    print(1);
    sys.RemoveBody(sys.GetBodies()[2]);
    sys.Setup();
    print(2);
    sys.RemoveBody(sys.GetBodies().back());
    sys.Setup();
    print(3);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(7);
    sys.AddBody(body);
    sys.Setup();
    print(4);
    body = chrono_types::make_shared<ChBody>();
    body->SetMass(8);
    sys.AddBody(body);
    sys.Setup();
    print(5);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-remove-index.csv"
