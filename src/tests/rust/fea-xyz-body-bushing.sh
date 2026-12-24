#!/usr/bin/env bash
# Usage: bash fea-xyz-body-bushing.sh BUILD OUT (FEA-enabled shared Chrono_core)
# ChLoadNodeXYZBodyBushing: the free ChBody and ChElementTetraCorot_4 of fea-linearized-damping.sh with two bushings
# in a ChLoadContainer in place of the springs. Bushing 0 on node 1 keeps the application frame of the constructor
# (at the node, world axes): ChFunctionInterp forces on X (-0.005, 2), (0, 0), (0.005, -3) clamped and on Y (-0.01, 2),
# (0.005, -1), (0.02, -5) extrapolated, the default zero function on Z, damping (1, 2, 3) N s/m. Bushing 1 on node 2
# has SetApplicationFrameB at (0.1, -0.1, -0.2) turned 0.4 rad about Z: forces on X (-1, 100), (1, -100) extrapolated,
# on Y (-0.02, 3), (0.02, -3) clamped and on Z (-0.5, 30), (-0.3, 10), (-0.2, 0) extrapolated, damping 0.5 N s/m on each
# axis. Two runs of 50 steps of 2 ms of ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in a ChSystemSMC:
# bushing 0 SetStiff(true) (run 0) and both plain (run 1).
# The table, headerless, 17 significant digits: run, step (0 for the initial state), time, the state of the body
# (position, quaternion, velocity, local angular velocity), of nodes 1-4 (position, velocity), then GetForce of the
# two bushings (local force on the node).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/bushing.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;

static void put(const ChVector3d& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }
static void put(const ChQuaternion<>& q) { std::cout << "," << q.e0() << "," << q.e1() << "," << q.e2() << "," << q.e3(); }

static void run(int id, bool stiff, double dt, int steps) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX(ChVector3d(0.02, 0.03, 0.04));
    body->SetPos(ChVector3d(0, 0, 0.3));
    body->SetRot(QuatFromAngleAxis(0.2, ChVector3d(1, 1, 1).GetNormalized()));
    body->SetPosDt(ChVector3d(0.1, 0, 0));
    body->SetAngVelLocal(ChVector3d(0, 0.5, 0));
    sys.AddBody(body);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> tet;
    for (auto p : {ChVector3d(-0.1, -0.1, 0), ChVector3d(0.1, -0.1, 0), ChVector3d(-0.1, 0.1, 0), ChVector3d(0, 0, 0.1)}) {
        tet.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        mesh->AddNode(tet.back());
    }
    auto elastic = chrono_types::make_shared<ChContinuumElastic>();
    elastic->SetDensity(1000.);
    elastic->SetYoungModulus(2e6);
    elastic->SetPoissonRatio(0.3);
    elastic->SetRayleighDampingAlpha(0.1);
    elastic->SetRayleighDampingBeta(0.001);
    auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(tet[0], tet[1], tet[2], tet[3]);
    tetra->SetMaterial(elastic);
    mesh->AddElement(tetra);
    sys.Add(mesh);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto table = [](std::vector<std::pair<double, double>> points, bool extrapolate) {
        auto f = chrono_types::make_shared<ChFunctionInterp>();
        for (auto& p : points)
            f->AddPoint(p.first, p.second);
        f->SetExtrapolate(extrapolate);
        return f;
    };
    auto b0 = chrono_types::make_shared<ChLoadNodeXYZBodyBushing>(tet[0], body);
    b0->SetFunctionForceX(table({{-0.005, 2}, {0, 0}, {0.005, -3}}, false));
    b0->SetFunctionForceY(table({{-0.01, 2}, {0.005, -1}, {0.02, -5}}, true));
    b0->SetDamping(ChVector3d(1, 2, 3));
    b0->SetStiff(stiff);
    loads->Add(b0);
    auto b1 = chrono_types::make_shared<ChLoadNodeXYZBodyBushing>(tet[1], body);
    b1->SetApplicationFrameB(ChFrame<>(ChVector3d(0.1, -0.1, -0.2), QuatFromAngleAxis(0.4, ChVector3d(0, 0, 1))));
    b1->SetFunctionForceX(table({{-1, 100}, {1, -100}}, true));
    b1->SetFunctionForceY(table({{-0.02, 3}, {0.02, -3}}, false));
    b1->SetFunctionForceZ(table({{-0.5, 30}, {-0.3, 10}, {-0.2, 0}}, true));
    b1->SetDamping(ChVector3d(0.5, 0.5, 0.5));
    loads->Add(b1);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto print = [&](int step) {
        std::cout << id << "," << step << "," << sys.GetChTime();
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
        for (auto& n : tet) {
            put(n->GetPos());
            put(n->GetPosDt());
        }
        put(b0->GetForce());
        put(b1->GetForce());
        std::cout << "\n";
    };
    print(0);
    for (int step = 1; step <= steps; step++) {
        sys.DoStepDynamics(dt);
        print(step);
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, true, 2e-3, 50);
    run(1, false, 2e-3, 50);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/bushing.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bushing"
"$out/bushing" > "$out/fea-xyz-body-bushing.csv"
