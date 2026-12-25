#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-load-modulation.sh BUILD OUT (shared Chrono_core)
# SetModulationFunction of the ChLoadsBody classes with other functions than a constant, a ramp, a sine and a sine step:
# 30 steps of 0.01 s of a ChSystemNSC without gravity (EULER_IMPLICIT_LINEARIZED, ChSolverSparseLU). SI units.
# Bodies: 0 (mass 2, inertia 0.1 0.2 0.3) turned by 0.3 rad about (1, 1, 0), 1 (mass 1.5, inertia 0.05 0.06 0.07) at
# (1, 0, 0), 2 (mass 3, inertia 0.5 0.4 0.3) at (2, 0, 0) turned by 0.6 rad about (1, 1, 1), 3 fixed at (3, 0, 0).
# Loads in one ChLoadContainer:
#   L0 ChLoadBodyForce on body 0: (1, -2, 0.5) local at (0.1, 0.2, -0.3) local, ChFunctionPoly345(height 2, width 0.2).
#   L1 ChLoadBodyTorque on body 1: (0.3, 0.1, -0.2) world, ChFunctionInterp with (0, 1), (0.055, -2), (0.12, 3), (0.2, 0.5).
#   L2 ChLoadBodyBodyTorque, bodies 1 and 2: (0.3, -0.2, 0.5) local, ChFunctionOperator, the product of ChFunctionSine(2,
#      4 Hz, 0.3) and ChFunctionRamp(1, 3). Before step 16 SetModulationFunction(ChFunctionRepeat(ChFunctionPoly345(4,
#      0.05), 0, 0.05)), which acts from step 17 on: a step takes the loads of the last update.
#   L3 ChLoadBodyForce on the fixed body 3: (0, 0, 3) world, the function of L0: the scale stays 1.
# Rows (no header, 17 significant digits): step (0 the start), time, L0 GetForce (3), L1 GetTorque (3), L3 GetForce (3),
# then for bodies 0, 1 and 2 the position, quaternion, velocity and angular velocity in world axes (13 each).
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
cat > "$tmp/modulation.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionOperator.h"
#include "chrono/functions/ChFunctionPoly345.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;
using V = ChVector3d;

static void Put(const V& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    std::shared_ptr<ChBody> b[4];
    const double mass[4] = {2, 1.5, 3, 1};
    const V inertia[4] = {V(0.1, 0.2, 0.3), V(0.05, 0.06, 0.07), V(0.5, 0.4, 0.3), V(1, 1, 1)};
    const ChQuaterniond turn[4] = {QuatFromAngleAxis(0.3, V(1, 1, 0).GetNormalized()), QUNIT,
                                   QuatFromAngleAxis(0.6, V(1, 1, 1).GetNormalized()), QUNIT};
    for (int i = 0; i < 4; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        b[i]->SetMass(mass[i]);
        b[i]->SetInertiaXX(inertia[i]);
        b[i]->SetPos(V(i, 0, 0));
        b[i]->SetRot(turn[i]);
        b[i]->SetFixed(i == 3);
        sys.AddBody(b[i]);
    }
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    auto poly = chrono_types::make_shared<ChFunctionPoly345>(2.0, 0.2);
    auto l0 = chrono_types::make_shared<ChLoadBodyForce>(b[0], V(1, -2, 0.5), true, V(0.1, 0.2, -0.3), true);
    l0->SetModulationFunction(poly);
    auto table = chrono_types::make_shared<ChFunctionInterp>();
    table->AddPoint(0, 1);
    table->AddPoint(0.055, -2);
    table->AddPoint(0.12, 3);
    table->AddPoint(0.2, 0.5);
    auto l1 = chrono_types::make_shared<ChLoadBodyTorque>(b[1], V(0.3, 0.1, -0.2), false);
    l1->SetModulationFunction(table);
    auto product = chrono_types::make_shared<ChFunctionOperator>();
    product->SetFirstOperandFunction(chrono_types::make_shared<ChFunctionSine>(2.0, 4.0, 0.3));
    product->SetSecondOperandFunction(chrono_types::make_shared<ChFunctionRamp>(1.0, 3.0));
    product->SetOperationType(ChFunctionOperator::MUL);
    auto l2 = chrono_types::make_shared<ChLoadBodyBodyTorque>(b[1], b[2], V(0.3, -0.2, 0.5), true);
    l2->SetModulationFunction(product);
    auto l3 = chrono_types::make_shared<ChLoadBodyForce>(b[3], V(0, 0, 3), false, VNULL, true);
    l3->SetModulationFunction(poly);
    container->Add(l0);
    container->Add(l1);
    container->Add(l2);
    container->Add(l3);
    sys.Update(0.0, UpdateFlags::UPDATE_ALL);
    for (int step = 0; step <= 30; step++) {
        if (step == 16)
            l2->SetModulationFunction(chrono_types::make_shared<ChFunctionRepeat>(
                chrono_types::make_shared<ChFunctionPoly345>(4.0, 0.05), 0.0, 0.05));
        if (step > 0 && !sys.DoStepDynamics(0.01))
            throw std::runtime_error("integration failed");
        std::cout << step << ',' << sys.GetChTime();
        Put(l0->GetForce());
        Put(l1->GetTorque());
        Put(l3->GetForce());
        for (int i = 0; i < 3; i++) {
            const ChQuaterniond q = b[i]->GetRot();
            Put(b[i]->GetPos());
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            Put(b[i]->GetPosDt());
            Put(b[i]->GetAngVelParent());
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/modulation.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/modulation"
"$tmp/modulation" > "$out/cpp.csv"
