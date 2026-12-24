#!/usr/bin/env bash
# Usage: bash shafts-torsion-damper-step.sh BUILD OUT
# ChShaftsTorsionSpringDamper stepped in a ChSystemNSC (linearized implicit Euler, SparseQR solver). The load is stiff
# without an analytic Jacobian, so ChLoadBase::Update computes K and R by differences (ChLoad.cpp:45-51, :419-458) and
# leaves the generalized load of its last evaluation, at the speed of shaft 2 plus 1e-8 rad/s, for the step.
# Shaft A (inertia 0.5, applied load 2 N m) and shaft B (inertia 0.2):
#   scene 0: stiffness 400 N m/rad, damping 3 N m s/rad, rest phase 0.05 rad, speeds 3 and -1 rad/s;
#   scene 1: a pure damper (stiffness 0, damping 20 N m s/rad), rest phase 0;
#   scene 2: scene 0 with shaft B fixed and given a speed of 2 rad/s (SetPosDt after SetFixed);
#   scene 3: a stiff spring (stiffness 5e4 N m/rad, damping 0.5) with rest phase -0.3 rad.
# 200 steps of 1 ms. Headerless cpp.csv, one row per step: scene, step, time, angle and speed of A, angle and speed of
# B, GetTorque, with 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shafts-torsion-damper-step.XXXXXXXX")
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
    const double k = scene == 1 ? 0 : (scene == 3 ? 5e4 : 400);
    const double d = scene == 1 ? 20 : (scene == 3 ? 0.5 : 3);
    auto spring = chrono_types::make_shared<ChShaftsTorsionSpringDamper>(a, b, k, d);
    if (scene != 1)
        spring->SetRestPhase(scene == 3 ? -0.3 : 0.05);
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    container->Add(spring);
    for (int step = 1; step <= 200; ++step) {
        if (!sys.DoStepDynamics(1e-3))
            throw std::runtime_error("integration failed");
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << a->GetPos() << ',' << a->GetPosDt()
                  << ',' << b->GetPos() << ',' << b->GetPosDt() << ',' << spring->GetTorque() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; scene++)
        run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
