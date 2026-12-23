#!/usr/bin/env bash
# Usage: bash fea-mixed-face.sh BUILD OUT (FEA-enabled shared Chrono_core)
# ChLoad<ChLoaderPressure> on ChTetrahedronFace faces in a ChLoadContainer of a ChSystemSMC (gravity (0, 0, -9.81)),
# stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, 50 steps of 1 ms. Two ChElementTetraCorot_4
# (density 1000, E 1e5, nu 0.3, Rayleigh alpha 0.1, beta 0.001) on the ChNodeFEAxyz nodes 0-4 at (0, 0, 0), (0.2, 0, 0),
# (0, 0.2, 0), (0.05, 0.05, 0.2), (0.2, 0.2, 0.2): element 0 on nodes 0 1 2 3, element 1 on nodes 1 2 3 4; nodes 0-2
# fixed. Loads: 2000 Pa on face 1 of element 1 with 3 integration points, SetStiff(true); -1000 Pa on face 0 of
# element 0 with one point, not stiff.
# The table, headerless, 17 significant digits:
#   1, node, position, velocity (initial);
#   2, step, time, then the position and velocity of nodes 0-4, after the step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/face.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChTetrahedronFace.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;

static void put(const ChVector3d& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }

int main() {
    std::cout << std::setprecision(17);
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (auto p : {ChVector3d(0, 0, 0), ChVector3d(0.2, 0, 0), ChVector3d(0, 0.2, 0), ChVector3d(0.05, 0.05, 0.2),
                   ChVector3d(0.2, 0.2, 0.2)}) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        nodes.back()->SetFixed(nodes.size() <= 3);
        mesh->AddNode(nodes.back());
    }
    auto elastic = chrono_types::make_shared<ChContinuumElastic>();
    elastic->SetDensity(1000.);
    elastic->SetYoungModulus(1e5);
    elastic->SetPoissonRatio(0.3);
    elastic->SetRayleighDampingAlpha(0.1);
    elastic->SetRayleighDampingBeta(0.001);
    std::vector<std::shared_ptr<ChElementTetraCorot_4>> tetras;
    for (auto ids : {std::vector<int>{0, 1, 2, 3}, std::vector<int>{1, 2, 3, 4}}) {
        auto tetra = chrono_types::make_shared<ChElementTetraCorot_4>();
        tetra->SetNodes(nodes[ids[0]], nodes[ids[1]], nodes[ids[2]], nodes[ids[3]]);
        tetra->SetMaterial(elastic);
        mesh->AddElement(tetra);
        tetras.push_back(tetra);
    }
    sys.Add(mesh);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto add = [&](int element, int face, double pressure, int points, bool stiff) {
        auto loader = chrono_types::make_shared<ChLoaderPressure>(
            chrono_types::make_shared<ChTetrahedronFace>(tetras[element], static_cast<char>(face)));
        loader->SetPressure(pressure);
        loader->SetIntegrationPoints(points);
        loader->SetStiff(stiff);
        loads->Add(chrono_types::make_shared<ChLoad>(loader));
    };
    add(1, 1, 2000, 3, true);
    add(0, 0, -1000, 1, false);

    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    for (size_t i = 0; i < nodes.size(); i++) {
        std::cout << "1," << i;
        put(nodes[i]->GetPos());
        put(nodes[i]->GetPosDt());
        std::cout << "\n";
    }
    for (int step = 1; step <= 50; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << "2," << step << "," << sys.GetChTime();
        for (auto& n : nodes) {
            put(n->GetPos());
            put(n->GetPosDt());
        }
        std::cout << "\n";
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/face.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/face"
"$out/face" > "$out/fea-mixed-face.csv"
