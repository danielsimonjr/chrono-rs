#!/usr/bin/env bash
# bash core-remove-all.sh BUILD OUT. ChSystem::RemoveAllLinks and RemoveAllBodies on a ChSystemNSC without collision,
# gravity (0, 0, -9.81) and steps of 0.01 s. Body 0 is fixed at the origin; body 1 (1 kg, inertia 0.02 kg m2) at
# (1, 0, 0) hangs from a ChLinkDistance to the origin; body 2 (1 kg) at (0, 1, 0) hangs from a ChLinkTSDA to (0, 1, 1)
# (rest length 0.5 m, 50 N/m, 1 N s/m). Steps 1 to 10 run with the links; RemoveAllLinks before step 11; RemoveAllBodies
# before step 21; AddBody of a 2 kg body at (0, 0, 2) moving at (1, 0, 0) m/s before step 22; 30 steps. Each row: step,
# time, GetNumBodies, GetNumLinks, position and velocity of body 1 and of body 2, or of the added body and zeros once
# the bodies are removed.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-remove-all.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

static void state(const std::shared_ptr<ChBody>& b) {
    if (!b) {
        std::cout << ",0,0,0,0,0,0";
        return;
    }
    const ChVector3d p = b->GetPos(), v = b->GetPosDt();
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto b1 = chrono_types::make_shared<ChBody>();
    b1->SetInertiaXX({0.02, 0.02, 0.02});
    b1->SetPos({1, 0, 0});
    sys.AddBody(b1);
    auto b2 = chrono_types::make_shared<ChBody>();
    b2->SetInertiaXX({0.02, 0.02, 0.02});
    b2->SetPos({0, 1, 0});
    sys.AddBody(b2);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(ground, b1, false, ChVector3d(0, 0, 0), ChVector3d(1, 0, 0));
    sys.AddLink(rod);
    auto spring = chrono_types::make_shared<ChLinkTSDA>();
    spring->Initialize(ground, b2, false, ChVector3d(0, 1, 1), ChVector3d(0, 1, 0));
    spring->SetRestLength(0.5);
    spring->SetSpringCoefficient(50);
    spring->SetDampingCoefficient(1);
    sys.AddLink(spring);
    std::shared_ptr<ChBody> first = b1, second = b2;
    for (int step = 1; step <= 30; ++step) {
        if (step == 11)
            sys.RemoveAllLinks();
        if (step == 21) {
            sys.RemoveAllBodies();
            first = nullptr;
            second = nullptr;
        }
        if (step == 22) {
            auto added = chrono_types::make_shared<ChBody>();
            added->SetMass(2);
            added->SetInertiaXX({0.02, 0.02, 0.02});
            added->SetPos({0, 0, 2});
            added->SetPosDt({1, 0, 0});
            sys.AddBody(added);
            first = added;
        }
        sys.DoStepDynamics(0.01);
        std::cout << step << ',' << sys.GetChTime() << ',' << sys.GetNumBodies() << ',' << sys.GetNumLinks();
        state(first);
        state(second);
        std::cout << '\n';
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-remove-all.csv"
