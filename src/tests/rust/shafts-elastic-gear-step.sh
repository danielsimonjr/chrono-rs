#!/usr/bin/env bash
# Usage: bash shafts-elastic-gear-step.sh BUILD OUT
# ChShaftsElasticGear stepped in a ChSystemNSC (linearized implicit Euler, SparseQR solver; the load is stiff, so the
# step matrix holds its numerical K and R). Shaft A (inertia 0.5, applied load 2 N m) and shaft B (inertia 0.2):
#   scene 0: teeth stiffness 1e5 N/m, damping 50 N s/m, Ra 0.1 m, ratio from radii 0.1 and 0.25 (outer, 0.4), rest
#            phase 0.05 rad, speeds 3 and -1 rad/s;
#   scene 1: a pure damper (stiffness 0, damping 200 N s/m) with the same gear;
#   scene 2: scene 0 with shaft B fixed and given a speed of 2 rad/s (SetPosDt after SetFixed);
#   scene 3: an inner gear (ratio from radii 0.1 and 0.3, internal) with stiffness 2e5 and damping 10.
# 200 steps of 1 ms. Headerless cpp.csv, one row per step: scene, step, time, angle and speed of A, angle and speed of
# B, GetContactForce, with 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shafts-elastic-gear-step.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsLoads.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    auto a = chrono_types::make_shared<ChShaft>();
    a->SetInertia(0.5);
    a->SetAppliedLoad(2);
    a->SetPosDt(3);
    sys.AddShaft(a);
    auto b = chrono_types::make_shared<ChShaft>();
    b->SetInertia(0.2);
    b->SetPosDt(-1);
    sys.AddShaft(b);
    if (scene == 2) {
        b->SetFixed(true);
        b->SetPosDt(2);
    }
    const double k = scene == 1 ? 0 : (scene == 3 ? 2e5 : 1e5);
    const double d = scene == 1 ? 200 : (scene == 3 ? 10 : 50);
    auto gear = chrono_types::make_shared<ChShaftsElasticGear>(a, b, k, d, 0.1, -1);
    gear->SetTransmissionRatioFromRadii(0.1, scene == 3 ? 0.3 : 0.25, scene == 3);
    if (scene != 1)
        gear->SetRestPhase(0.05);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    container->Add(gear);
    for (int step = 1; step <= 200; ++step) {
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << a->GetPos() << ',' << a->GetPosDt()
                  << ',' << b->GetPos() << ',' << b->GetPosDt() << ',' << gear->GetContactForce() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
