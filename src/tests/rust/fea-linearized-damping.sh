#!/usr/bin/env bash
# Usage: bash fea-linearized-damping.sh BUILD OUT (FEA-enabled shared Chrono_core)
# The damping Jacobian in ChTimestepperEulerImplicitLinearized: the body, tetrahedron and three
# ChLoadNodeXYZBodySpring of fea-mixed-loads.sh (no bushings), with the rest length of the second spring 0.1 m
# (stiffness 300 N/m, damping 2 N s/m), stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in
# a ChSystemSMC. Four runs: the second spring SetStiff(true) and SetStiff(false), each over 60 ms in steps of 1 ms
# and of 0.1 ms; the other two springs are not stiff.
# The table, headerless, 17 significant digits: run (0 stiff 1 ms, 1 plain 1 ms, 2 stiff 0.1 ms, 3 plain 0.1 ms),
# step, time, then the states of the body (position, quaternion, velocity, local angular velocity) and of nodes 1-4
# (position, velocity) after the step; the 0.1 ms runs print every tenth step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/damping.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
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

static void run(int id, bool stiff, double dt, int steps, int every) {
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
    const double k[3] = {200, 300, 400}, r[3] = {1, 2, 3}, rest[3] = {0.25, 0.1, 0.31};
    const ChVector3d at[3] = {ChVector3d(-0.1, -0.1, 0), ChVector3d(0.1, -0.1, 0), ChVector3d(-0.1, 0.1, 0)};
    for (int i = 0; i < 3; i++) {
        auto spring = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(tet[i], body, k[i], r[i], rest[i]);
        spring->SetApplicationFrameB(ChFrame<>(at[i]));
        spring->SetStiff(i == 1 && stiff);
        loads->Add(spring);
    }
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    for (int step = 1; step <= steps; step++) {
        sys.DoStepDynamics(dt);
        if (step % every)
            continue;
        std::cout << id << "," << step << "," << sys.GetChTime();
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
        for (auto& n : tet) {
            put(n->GetPos());
            put(n->GetPosDt());
        }
        std::cout << "\n";
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, true, 1e-3, 60, 1);
    run(1, false, 1e-3, 60, 1);
    run(2, true, 1e-4, 600, 10);
    run(3, false, 1e-4, 600, 10);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/damping.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/damping"
"$out/damping" > "$out/fea-linearized-damping.csv"
