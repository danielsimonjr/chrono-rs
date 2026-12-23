#!/usr/bin/env bash
# Usage: bash fea-mixed-loads.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Node-to-body loads in a ChLoadContainer of a ChSystemSMC (gravity (0, 0, -9.81), no collision), stepped by
# ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, 60 steps of 1 ms:
#   body   a free ChBody (node 0 of the table) of mass 2 and inertia diag(0.02, 0.03, 0.04) at (0, 0, 0.3), rotated
#          by 0.2 rad about (1, 1, 1)/sqrt(3), with the velocity (0.1, 0, 0) and the local angular velocity (0, 0.5, 0);
#   tetra  one ChElementTetraCorot_4 (density 1000, E 2e6, nu 0.3, Rayleigh alpha 0.1, beta 0.001) on the ChNodeFEAxyz
#          nodes 1-4 at (-0.1, -0.1, 0), (0.1, -0.1, 0), (-0.1, 0.1, 0), (0, 0, 0.1);
#   springs ChLoadNodeXYZBodySpring from nodes 1, 2, 3 to the body points of the local application frames (-0.1, -0.1,
#          0), (0.1, -0.1, 0), (-0.1, 0.1, 0) (SetApplicationFrameB), stiffness 200, 300, 400, damping 1, 2, 3, rest
#          length 0.25, 0.28, 0.31; the first two SetStiff(true), the third not;
#   node 5 a ChNodeFEAxyzrot of mass 0.5 and inertia diag(0.001, 0.002, 0.003) at (0.3, 0, 0.3) with the local angular
#          velocity (0, 0, 2), joined to the body by a ChLoadNodeXYZRotBodyBushingMate at (0.2, 0, 0.3) (identity
#          rotation) with stiffness (500, 600, 700), damping (1, 1.5, 2), rotational stiffness (5, 6, 7) and
#          rotational damping (0.01, 0.02, 0.03);
#   node 6 a ChNodeFEAxyzrot of mass 0.4 and inertia diag(0.002, 0.002, 0.002) at (-0.3, 0, 0.3), joined to the body by a
#          ChLoadNodeXYZRotBodyBushingGeneric at (-0.2, 0, 0.3), rotated 0.3 rad about Z, whose stiffness is 400 I plus
#          30 in the (0, 4) and (4, 0) entries with 3 I on the rotations, and whose damping is 0.5 I.
# The table, headerless, 17 significant digits:
#   1, node, kind (0 xyz, 3 xyzrot, 4 body), the position-level and velocity-level state (initial);
#   2, step, time, the states of nodes 0-6 in order, then GetForce of the three springs (local in their frame B), then
#      GetForce and GetTorque of the two bushings, after the step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/loads.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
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

int main() {
    std::cout << std::setprecision(17);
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

    auto mate_node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(0.3, 0, 0.3)));
    mate_node->SetMass(0.5);
    mate_node->GetInertia() = ChMatrix33<>(ChVector3d(0.001, 0.002, 0.003));
    mate_node->SetAngVelLocal(ChVector3d(0, 0, 2));
    mesh->AddNode(mate_node);
    auto generic_node = chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(-0.3, 0, 0.3)));
    generic_node->SetMass(0.4);
    generic_node->GetInertia() = ChMatrix33<>(ChVector3d(0.002, 0.002, 0.002));
    mesh->AddNode(generic_node);
    sys.Add(mesh);

    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    std::vector<std::shared_ptr<ChLoadNodeXYZBodySpring>> springs;
    const double k[3] = {200, 300, 400}, r[3] = {1, 2, 3}, rest[3] = {0.25, 0.28, 0.31};
    const ChVector3d at[3] = {ChVector3d(-0.1, -0.1, 0), ChVector3d(0.1, -0.1, 0), ChVector3d(-0.1, 0.1, 0)};
    for (int i = 0; i < 3; i++) {
        auto spring = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(tet[i], body, k[i], r[i], rest[i]);
        spring->SetApplicationFrameB(ChFrame<>(at[i]));
        spring->SetStiff(i < 2);
        loads->Add(spring);
        springs.push_back(spring);
    }
    auto mate = chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingMate>(
        mate_node, body, ChFrame<>(ChVector3d(0.2, 0, 0.3)), ChVector3d(500, 600, 700), ChVector3d(1, 1.5, 2),
        ChVector3d(5, 6, 7), ChVector3d(0.01, 0.02, 0.03));
    loads->Add(mate);
    ChMatrix66d stiffness = 400 * ChMatrix66d::Identity();
    for (int i = 3; i < 6; i++)
        stiffness(i, i) = 3;
    stiffness(0, 4) = stiffness(4, 0) = 30;
    ChMatrix66d damping = 0.5 * ChMatrix66d::Identity();
    auto generic = chrono_types::make_shared<ChLoadNodeXYZRotBodyBushingGeneric>(
        generic_node, body, ChFrame<>(ChVector3d(-0.2, 0, 0.3), QuatFromAngleZ(0.3)), stiffness, damping);
    loads->Add(generic);

    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    auto body_state = [&]() {
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
    };
    auto rot_state = [&](const std::shared_ptr<ChNodeFEAxyzrot>& n) {
        put(n->GetPos());
        put(n->GetRot());
        put(n->GetPosDt());
        put(n->GetAngVelLocal());
    };
    auto states = [&]() {
        body_state();
        for (auto& n : tet) {
            put(n->GetPos());
            put(n->GetPosDt());
        }
        rot_state(mate_node);
        rot_state(generic_node);
    };
    std::cout << "1,0,4";
    body_state();
    std::cout << "\n";
    for (int i = 0; i < 4; i++) {
        std::cout << "1," << i + 1 << ",0";
        put(tet[i]->GetPos());
        put(tet[i]->GetPosDt());
        std::cout << "\n";
    }
    std::cout << "1,5,3";
    rot_state(mate_node);
    std::cout << "\n1,6,3";
    rot_state(generic_node);
    std::cout << "\n";
    for (int step = 1; step <= 60; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << "2," << step << "," << sys.GetChTime();
        states();
        for (auto& s : springs)
            put(s->GetForce());
        put(mate->GetForce());
        put(mate->GetTorque());
        put(generic->GetForce());
        put(generic->GetTorque());
        std::cout << "\n";
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/loads.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/loads"
"$out/loads" > "$out/fea-mixed-loads.csv"
