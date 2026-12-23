#!/usr/bin/env bash
# Usage: bash fea-bar-step.sh BUILD OUT (FEA-enabled shared Chrono_core)
# ChElementBar in ChTimestepperEulerImplicitLinearized with ChSolverSparseLU in a ChSystemSMC with gravity: a free
# ChBody hangs by a ChLinkNodeFrame from node 4, which three bars hold to the fixed nodes 5 and 6 and to node 3 of a
# free ChElementTetraCorot_4 (nodes 0-3), whose node 0 a fourth bar holds to node 5. Rayleigh damping of the bars
# 0.002 s, 0, 0.002 s and 0.01 s; node 4 has a mass of 0.2 kg and a load, and the bars turn and stretch.
# Runs: 0, 60 steps of 1 ms; 1, 60 steps of 1 ms with a retained velocity of the fixed node 5.
# Run 2 is DoStaticLinear of a tripod of bars (free node 0, fixed nodes 1-3) with a load on the free node, called twice.
# The table, headerless, 17 significant digits: run, step, time, then in runs 0 and 1 the state of the body (position,
# quaternion, velocity, local angular velocity), of nodes 0-4 (position, velocity) and the forces of the four bars; in
# run 2 the position of node 0 and the forces of the three bars, filled with zeros.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/barstep.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementBar.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;

typedef std::vector<std::shared_ptr<ChNodeFEAxyz>> Nodes;
typedef std::vector<std::shared_ptr<ChElementBar>> Bars;

static void put(const ChVector3d& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }
static void put(const ChQuaternion<>& q) { std::cout << "," << q.e0() << "," << q.e1() << "," << q.e2() << "," << q.e3(); }

static Nodes nodes(ChMesh& mesh, const std::vector<ChVector3d>& points) {
    Nodes list;
    for (auto& p : points) {
        list.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        mesh.AddNode(list.back());
    }
    return list;
}

static void bar(ChMesh& mesh, Bars& bars, const Nodes& n, int a, int b, double area, double density, double young, double damping) {
    auto e = chrono_types::make_shared<ChElementBar>();
    e->SetNodes(n[a], n[b]);
    e->SetArea(area);
    e->SetDensity(density);
    e->SetYoungModulus(young);
    e->SetRayleighDamping(damping);
    mesh.AddElement(e);
    bars.push_back(e);
}

static void dynamic(int id, const ChVector3d& held) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX(ChVector3d(0.02, 0.03, 0.04));
    body->SetPos(ChVector3d(0.4, 0, -0.2));
    body->SetRot(QuatFromAngleAxis(0.2, ChVector3d(1, 1, 1).GetNormalized()));
    body->SetPosDt(ChVector3d(0.1, 0, 0));
    body->SetAngVelLocal(ChVector3d(0, 0.5, 0));
    sys.AddBody(body);
    auto mesh = chrono_types::make_shared<ChMesh>();
    Nodes n = nodes(*mesh, {ChVector3d(-0.1, -0.1, 0), ChVector3d(0.1, -0.1, 0), ChVector3d(-0.1, 0.1, 0), ChVector3d(0, 0, 0.1),
                            ChVector3d(0.4, 0, -0.1), ChVector3d(0.1, 0.2, 0.6), ChVector3d(0.8, -0.1, 0.5)});
    n[4]->SetMass(0.2);
    n[4]->SetForce(ChVector3d(3, -2, 5));
    n[4]->SetPosDt(ChVector3d(0.1, 0.05, 0));
    n[5]->SetFixed(true);
    n[5]->SetPosDt(held);
    n[6]->SetFixed(true);
    auto elastic = chrono_types::make_shared<ChContinuumElastic>();
    elastic->SetDensity(1000.);
    elastic->SetYoungModulus(2e6);
    elastic->SetPoissonRatio(0.3);
    elastic->SetRayleighDampingAlpha(0.1);
    elastic->SetRayleighDampingBeta(0.001);
    auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(n[0], n[1], n[2], n[3]);
    tetra->SetMaterial(elastic);
    mesh->AddElement(tetra);
    Bars bars;
    bar(*mesh, bars, n, 4, 5, 1e-4, 2000, 2e7, 0.002);
    bar(*mesh, bars, n, 6, 4, 2e-4, 1500, 1e7, 0);
    bar(*mesh, bars, n, 3, 4, 1e-4, 3000, 3e6, 0.002);
    bar(*mesh, bars, n, 0, 5, 1e-4, 2000, 1e6, 0.01);
    sys.Add(mesh);
    auto link = chrono_types::make_shared<ChLinkNodeFrame>();
    link->Initialize(n[4], body);
    sys.Add(link);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    for (int step = 1; step <= 60; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << id << "," << step << "," << sys.GetChTime();
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
        for (int i = 0; i < 5; i++) {
            put(n[i]->GetPos());
            put(n[i]->GetPosDt());
        }
        for (auto& b : bars)
            std::cout << "," << b->GetCurrentForce();
        std::cout << "\n";
    }
}

static void tripod() {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto mesh = chrono_types::make_shared<ChMesh>();
    Nodes n = nodes(*mesh, {ChVector3d(0, 0, 0), ChVector3d(-1, 0.1, 0.2), ChVector3d(0.3, -1.2, 0), ChVector3d(0, 0.4, 0.9)});
    n[0]->SetMass(0.5);
    n[0]->SetForce(ChVector3d(100, 200, 300));
    for (int i = 1; i < 4; i++)
        n[i]->SetFixed(true);
    Bars bars;
    for (int i = 1; i < 4; i++)
        bar(*mesh, bars, n, 0, i, 1e-4, 2000, 2e8, 0.01);
    sys.Add(mesh);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    for (int step = 1; step <= 2; step++) {
        sys.DoStaticLinear();
        std::cout << "2," << step << "," << sys.GetChTime();
        put(n[0]->GetPos());
        for (auto& b : bars)
            std::cout << "," << b->GetCurrentForce();
        for (int i = 9; i < 50; i++)
            std::cout << ",0";
        std::cout << "\n";
    }
}

int main() {
    std::cout << std::setprecision(17);
    dynamic(0, VNULL);
    dynamic(1, ChVector3d(0.3, -0.2, 0.1));
    tripod();
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/barstep.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/barstep"
"$out/barstep" > "$out/fea-bar-step.csv"
