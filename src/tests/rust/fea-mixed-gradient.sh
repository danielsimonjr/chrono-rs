#!/usr/bin/env bash
# Usage: bash fea-mixed-gradient.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Two ChLoadNodeXYZBodySpring (not stiff) between ChNodeFEAxyzD nodes and a free ChBody in a ChLoadContainer of a
# ChSystemSMC without gravity, stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, 40 steps of 1 ms:
#   nodes 0-3  ChNodeFEAxyzD of one ChElementShellANCF_3423 (0.3 x 0.3, one layer 0.01 of ChMaterialShellANCF density
#              500, E 1e6, nu 0.3, alpha damping 0.01) at (0, 0, 0), (0.3, 0, 0), (0.3, 0.3, 0), (0, 0.3, 0), slopes
#              (0, 0, 1), nodes 0 and 3 fixed;
#   body 4     a ChBody of mass 2, inertia (0.02, 0.03, 0.04), at (0.5, 0.4, 0.05) turned by 0.3 rad about Z, with the
#              velocity (0, 0, 0.1) and the local angular velocity (0.2, -0.1, 0.3);
#   loads      node 2 to the body (stiffness 0.03, damping 0.001, rest length 0.1, application at the node position)
#              and node 1 to the body (stiffness 0.02, damping 0.0005, rest length 0.05, application (0.05, -0.02,
#              0.01) in body axes, SetApplicationFrameB).
# ChLoadNodeXYZBody::ComputeQ writes the body rows at the fixed offsets 3 and 6 (ChLoadsNodeXYZ.cpp:220-224), which
# are the slope rows of a ChNodeFEAxyzD: the table records that compiled behaviour. The slope rows have almost no
# mass, so the forces are small: with a stiffness of 300 N/m the compiled steps diverge to NaN within 9 steps.
# The table, headerless, 17 significant digits:
#   1, node, kind (1 xyzD, 4 body), the position-level and velocity-level state (initial);
#   2, step, time, the states of nodes 0-3 and of the body after the step (body: position, quaternion, velocity,
#      local angular velocity), then GetForce of the two loads.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/gradient.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

static void put(const Vec& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }
static void put(const ChQuaternion<>& q) { std::cout << "," << q.e0() << "," << q.e1() << "," << q.e2() << "," << q.e3(); }

int main() {
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(Vec(0, 0, 0));
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> nodes;
    for (const Vec& p : {Vec(0, 0, 0), Vec(0.3, 0, 0), Vec(0.3, 0.3, 0), Vec(0, 0.3, 0)}) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(p, Vec(0, 0, 1)));
        mesh->AddNode(nodes.back());
    }
    nodes[0]->SetFixed(true);
    nodes[3]->SetFixed(true);
    auto material = chrono_types::make_shared<ChMaterialShellANCF>(500, 1e6, 0.3);
    auto shell = chrono_types::make_shared<ChElementShellANCF_3423>();
    shell->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    shell->SetDimensions(0.3, 0.3);
    shell->AddLayer(0.01, 0, material);
    shell->SetAlphaDamp(0.01);
    mesh->AddElement(shell);
    sys.Add(mesh);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX(Vec(0.02, 0.03, 0.04));
    body->SetPos(Vec(0.5, 0.4, 0.05));
    body->SetRot(QuatFromAngleZ(0.3));
    body->SetPosDt(Vec(0, 0, 0.1));
    body->SetAngVelLocal(Vec(0.2, -0.1, 0.3));
    sys.AddBody(body);

    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto first = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(nodes[2], body, 0.03, 0.001, 0.1);
    auto second = chrono_types::make_shared<ChLoadNodeXYZBodySpring>(nodes[1], body, 0.02, 0.0005, 0.05);
    second->SetApplicationFrameB(ChFrame<>(Vec(0.05, -0.02, 0.01)));
    loads->Add(first);
    loads->Add(second);

    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto node_state = [&](size_t i) {
        put(nodes[i]->GetPos());
        put(nodes[i]->GetSlope1());
        put(nodes[i]->GetPosDt());
        put(nodes[i]->GetSlope1Dt());
    };
    auto body_state = [&]() {
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
    };
    for (size_t i = 0; i < nodes.size(); i++) {
        std::cout << "1," << i << ",1";
        node_state(i);
        std::cout << "\n";
    }
    std::cout << "1,4,4";
    body_state();
    std::cout << "\n";
    for (int step = 1; step <= 40; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << "2," << step << "," << sys.GetChTime();
        for (size_t i = 0; i < nodes.size(); i++)
            node_state(i);
        body_state();
        put(first->GetForce());
        put(second->GetForce());
        std::cout << "\n";
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/gradient.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/gradient"
"$out/gradient" > "$out/fea-mixed-gradient.csv"
