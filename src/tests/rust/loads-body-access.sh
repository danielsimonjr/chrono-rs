#!/usr/bin/env bash
# Usage: bash src/tests/rust/loads-body-access.sh BUILD OUT (shared Chrono_core)
# The accessors of the ChLoadsBody classes on registered loads, through 20 steps of 0.01 s of a ChSystemNSC (gravity
# -9.81 z, EULER_IMPLICIT_LINEARIZED, ChSolverSparseLU) with bodies 0 and 2 free and body 1 fixed. SI units.
# Loads, in one ChLoadContainer:
#   L0 ChLoadBodyForce on body 0: (1, -2, 0.5) local at (0.1, 0.2, -0.3) local, ChFunctionSine(1.5, 5 Hz, 0.2).
#      Before step 5 SetForce((-0.5, 1, 2), world); before step 8 SetApplicationPoint((0.05, -0.1, 0.2), world).
#   L1 ChLoadBodyForce on the fixed body 1: (0, 0, 3) world at its center, ChFunctionRamp(0.5, 2).
#   L2 ChLoadBodyTorque on body 2: (0.3, 0, -0.2) world, ChFunctionRamp(1, -20) (sign change at 0.05 s).
#      Before step 6 SetTorque((0, 0.4, 0.1), local).
#   B0 ChLoadBodyBodyBushingSpherical, bodies 0 and 2. Before step 9 SetApplicationFrameA and SetApplicationFrameB.
#   B1 ChLoadBodyBodyBushingMate, bodies 2 and 1.
#   B2 ChLoadBodyBodyBushingPlastic, bodies 0 and 1, yield (60, 60, 60) N, which the motion stays inside.
#   B3 ChLoadBodyBodyBushingGeneric, bodies 0 and 2, full K and R, neutral force, torque and displacement.
# Rows (headerless, 17 significant digits):
#   0, b, kind, values: the parameters of bushing b. Kinds: 0 GetApplicationFrameA (position, quaternion), 1
#     GetApplicationFrameB, 2 the indices of GetBodyA and GetBodyB, 3 GetStiffness, 4 GetDamping, 5 GetYield,
#     6 GetRotationalStiffness, 7 GetRotationalDamping, 8 GetStiffnessMatrix (row-major), 9 GetDampingMatrix,
#     10 GetNeutralForce, 11 GetNeutralTorque.
#   1, step, time, L0 GetForce (3), L0 GetApplicationPoint (3), L1 GetForce (3), L2 GetTorque (3), then bodies 0 and 2
#     (position, quaternion, velocity, angular velocity in world axes: 13 each), then for each bushing
#     GetAbsoluteFrameA (7), GetAbsoluteFrameB (7), GetForce (3), GetTorque (3) and, for B2, GetPlasticDeformation (3).
#     Step 0 is the state before the first step.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/access.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;
using V = ChVector3d;

static std::vector<double> out;
static void Put(double v) { out.push_back(v); }
static void Put(const V& v) { Put(v.x()); Put(v.y()); Put(v.z()); }
static void Put(const ChQuaternion<>& q) { Put(q.e0()); Put(q.e1()); Put(q.e2()); Put(q.e3()); }
static void Put(const ChFrame<>& f) { Put(f.GetPos()); Put(f.GetRot()); }
static void Flush() {
    std::cout << std::setprecision(17);
    for (size_t i = 0; i < out.size(); i++)
        std::cout << (i ? "," : "") << out[i];
    std::cout << "\n";
    out.clear();
}

int main() {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(V(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    std::shared_ptr<ChBody> b[3];
    for (int i = 0; i < 3; i++) {
        b[i] = chrono_types::make_shared<ChBody>();
        sys.AddBody(b[i]);
    }
    b[0]->SetMass(2.0);
    b[0]->SetInertiaXX(V(0.1, 0.2, 0.3));
    b[0]->SetPos(V(0, 0, 0));
    b[0]->SetRot(QuatFromAngleAxis(0.3, V(1, 1, 0).GetNormalized()));
    b[0]->SetPosDt(V(0.1, 0, 0));
    b[0]->SetAngVelParent(V(0.2, -0.1, 0.3));
    b[1]->SetPos(V(1, 0, 0));
    b[1]->SetFixed(true);
    b[2]->SetMass(1.5);
    b[2]->SetInertiaXX(V(0.05, 0.06, 0.07));
    b[2]->SetPos(V(0.5, 0.4, -0.2));
    b[2]->SetRot(QuatFromAngleZ(-0.4));
    b[2]->SetPosDt(V(0, -0.2, 0.1));
    b[2]->SetAngVelParent(V(0, 0.5, 0));

    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    auto l0 = chrono_types::make_shared<ChLoadBodyForce>(b[0], V(1, -2, 0.5), true, V(0.1, 0.2, -0.3), true);
    l0->SetModulationFunction(chrono_types::make_shared<ChFunctionSine>(1.5, 5.0, 0.2));
    auto l1 = chrono_types::make_shared<ChLoadBodyForce>(b[1], V(0, 0, 3), false, V(0, 0, 0), true);
    l1->SetModulationFunction(chrono_types::make_shared<ChFunctionRamp>(0.5, 2.0));
    auto l2 = chrono_types::make_shared<ChLoadBodyTorque>(b[2], V(0.3, 0, -0.2), false);
    l2->SetModulationFunction(chrono_types::make_shared<ChFunctionRamp>(1.0, -20.0));
    container->Add(l0);
    container->Add(l1);
    container->Add(l2);

    auto f0 = ChFrame<>(V(0.25, 0.2, -0.1), QuatFromAngleX(0.2));
    auto bs = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(b[0], b[2], f0, V(100, 200, 300), V(1, 2, 3));
    auto f1 = ChFrame<>(V(0.8, 0.2, 0), QuatFromAngleY(-0.3));
    auto bm = chrono_types::make_shared<ChLoadBodyBodyBushingMate>(b[2], b[1], f1, V(150, 150, 150), V(1, 1, 1),
                                                                   V(10, 20, 30), V(0.1, 0.1, 0.1));
    auto f2 = ChFrame<>(V(0.5, 0, 0), QUNIT);
    auto bp = chrono_types::make_shared<ChLoadBodyBodyBushingPlastic>(b[0], b[1], f2, V(500, 400, 300), V(2, 2, 2),
                                                                      V(60, 60, 60));
    ChMatrix66d K, R;
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++) {
            K(i, j) = (i == j ? (i < 3 ? 80.0 : 6.0) : 0.0) + 0.5 * (i + 1) - 0.3 * (j + 1) * (i % 2 ? 1 : -1);
            R(i, j) = (i == j ? (i < 3 ? 0.8 : 0.05) : 0.01 * (i - j));
        }
    auto f3 = ChFrame<>(V(0.3, 0.1, -0.15), QuatFromAngleZ(0.5));
    auto bg = chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(b[0], b[2], f3, K, R);
    bg->SetNeutralForce(V(0.2, -0.1, 0.3));
    bg->SetNeutralTorque(V(0.01, 0.02, -0.03));
    bg->NeutralDisplacement() = ChFrame<>(V(0.01, -0.02, 0.005), QuatFromAngleY(0.05));
    std::shared_ptr<ChLoadBodyBody> bush[4] = {bs, bm, bp, bg};
    for (auto& x : bush)
        container->Add(x);

    auto index = [&](std::shared_ptr<ChBody> body) {
        for (int i = 0; i < 3; i++)
            if (b[i] == body)
                return double(i);
        return -1.0;
    };
    for (int k = 0; k < 4; k++) {
        Put(0); Put(k); Put(0); Put(bush[k]->GetApplicationFrameA()); Flush();
        Put(0); Put(k); Put(1); Put(bush[k]->GetApplicationFrameB()); Flush();
        Put(0); Put(k); Put(2); Put(index(bush[k]->GetBodyA())); Put(index(bush[k]->GetBodyB())); Flush();
    }
    Put(0); Put(0); Put(3); Put(bs->GetStiffness()); Flush();
    Put(0); Put(0); Put(4); Put(bs->GetDamping()); Flush();
    Put(0); Put(2); Put(3); Put(bp->GetStiffness()); Flush();
    Put(0); Put(2); Put(4); Put(bp->GetDamping()); Flush();
    Put(0); Put(2); Put(5); Put(bp->GetYield()); Flush();
    Put(0); Put(1); Put(3); Put(bm->GetStiffness()); Flush();
    Put(0); Put(1); Put(4); Put(bm->GetDamping()); Flush();
    Put(0); Put(1); Put(6); Put(bm->GetRotationalStiffness()); Flush();
    Put(0); Put(1); Put(7); Put(bm->GetRotationalDamping()); Flush();
    Put(0); Put(3); Put(8);
    for (int i = 0; i < 36; i++) Put(bg->GetStiffnessMatrix()(i / 6, i % 6));
    Flush();
    Put(0); Put(3); Put(9);
    for (int i = 0; i < 36; i++) Put(bg->GetDampingMatrix()(i / 6, i % 6));
    Flush();
    Put(0); Put(3); Put(10); Put(bg->GetNeutralForce()); Flush();
    Put(0); Put(3); Put(11); Put(bg->GetNeutralTorque()); Flush();

    const double dt = 0.01;
    for (int step = 0; step <= 20; step++) {
        if (step > 0) {
            if (step == 5)
                l0->SetForce(V(-0.5, 1, 2), false);
            if (step == 6)
                l2->SetTorque(V(0, 0.4, 0.1), true);
            if (step == 8)
                l0->SetApplicationPoint(V(0.05, -0.1, 0.2), false);
            if (step == 9) {
                bs->SetApplicationFrameA(ChFrame<>(V(0.2, 0.1, 0), QuatFromAngleZ(0.1)));
                bs->SetApplicationFrameB(ChFrame<>(V(-0.3, -0.2, 0.1), QuatFromAngleX(-0.1)));
            }
            sys.DoStepDynamics(dt);
        }
        Put(1); Put(step); Put(sys.GetChTime());
        Put(l0->GetForce()); Put(l0->GetApplicationPoint()); Put(l1->GetForce()); Put(l2->GetTorque());
        for (int i : {0, 2}) {
            Put(b[i]->GetPos()); Put(b[i]->GetRot()); Put(b[i]->GetPosDt()); Put(b[i]->GetAngVelParent());
        }
        for (int k = 0; k < 4; k++) {
            Put(ChFrame<>(bush[k]->GetAbsoluteFrameA())); Put(ChFrame<>(bush[k]->GetAbsoluteFrameB()));
            Put(bush[k]->GetForce()); Put(bush[k]->GetTorque());
            if (k == 2)
                Put(bp->GetPlasticDeformation());
        }
        Flush();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/access.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/access"
"$tmp/access" > "$out/cpp.csv"
