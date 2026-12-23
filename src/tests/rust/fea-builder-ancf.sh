#!/usr/bin/env bash
# Usage: bash fea-builder-ancf.sh BUILD OUT [--3333] (FEA-enabled shared Chrono_core)
# ChBuilderBeamANCF_3243::BuildBeam of four ChElementBeamANCF_3243 from A (0, 0, 0) to B (1, 0.2, 0) with height
# 0.02, width 0.03, the nodal directions u (1, 0.2, 0), v (-0.2, 1, 0) and w (0, 0, 1) (normalized by the builder),
# gravity on and damping 0.01, of a ChMaterialBeamANCF (density 1000, E 1e7, nu 0.3, k1 = k2 0.83). The first node
# is fixed; the beam steps in a ChSystemSMC with gravity (0, 0, -9.81) by ChTimestepperEulerImplicitLinearized with
# ChSolverSparseLU, 30 steps of 1 ms.
# The table, headerless, 17 significant digits:
#   1, node, fixed, the 12 coordinates (position and the three gradients) of each built node;
#   3, element, its two node indices and its length, height and width (GetLengthX, GetThicknessY, GetThicknessZ);
#   2, step, time, then the 12 coordinates and 12 rates of each node, after the step.
# With --3333 (output fea-builder-ancf-3333.csv): ChBuilderBeamANCF_3333::BuildBeam of three ChElementBeamANCF_3333
# on the same segment, section, material and damping with the gradients (-0.2, 1, 0) and (0, 0, 1) (the builder's
# "direction" and "curvature" are the cross-section gradients d r / d y and d r / d z of ChElementBeamANCF_3333);
# its nodes are xyzDD (9 coordinates and 9 rates) in the builder's order (A, then middle and end of each element),
# and the element rows list the start, end and middle node indices with the length, height and width.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
mode=${3:-}
[[ -z $mode || $mode == --3333 ]] || { echo "unknown option $mode" >&2; exit 1; }
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/builder.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <type_traits>

#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;

static void put(const ChVector3d& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }

template <class Builder, class Node>
static void run(Builder& builder) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto mesh = chrono_types::make_shared<ChMesh>();
    auto material = chrono_types::make_shared<ChMaterialBeamANCF>(1000., 1e7, 0.3, 0.83, 0.83);
    if constexpr (std::is_same_v<Builder, ChBuilderBeamANCF_3243>)
        builder.BuildBeam(mesh, material, 4, ChVector3d(0, 0, 0), ChVector3d(1, 0.2, 0), 0.02, 0.03, ChVector3d(1, 0.2, 0),
                          ChVector3d(-0.2, 1, 0), ChVector3d(0, 0, 1), true, 0.01);
    else
        builder.BuildBeam(mesh, material, 3, ChVector3d(0, 0, 0), ChVector3d(1, 0.2, 0), 0.02, 0.03, ChVector3d(-0.2, 1, 0),
                          ChVector3d(0, 0, 1), true, 0.01);
    auto& nodes = builder.GetLastBeamNodes();
    auto& elements = builder.GetLastBeamElements();
    nodes[0]->SetFixed(true);
    sys.Add(mesh);
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto index = [&](const std::shared_ptr<ChNodeFEAbase>& n) {
        for (size_t i = 0; i < nodes.size(); i++)
            if (nodes[i] == n)
                return (int)i;
        return -1;
    };
    auto coordinates = [](const std::shared_ptr<Node>& n) {
        put(n->GetPos());
        put(n->GetSlope1());
        put(n->GetSlope2());
        if constexpr (std::is_same_v<Node, ChNodeFEAxyzDDD>)
            put(n->GetSlope3());
    };
    auto rates = [](const std::shared_ptr<Node>& n) {
        put(n->GetPosDt());
        put(n->GetSlope1Dt());
        put(n->GetSlope2Dt());
        if constexpr (std::is_same_v<Node, ChNodeFEAxyzDDD>)
            put(n->GetSlope3Dt());
    };
    for (size_t i = 0; i < nodes.size(); i++) {
        std::cout << "1," << i << "," << (nodes[i]->IsFixed() ? 1 : 0);
        coordinates(nodes[i]);
        std::cout << "\n";
    }
    for (size_t e = 0; e < elements.size(); e++) {
        auto& el = elements[e];
        std::cout << "3," << e << "," << index(el->GetNodeA()) << "," << index(el->GetNodeB());
        if constexpr (std::is_same_v<Node, ChNodeFEAxyzDD>)
            std::cout << "," << index(el->GetNodeC());
        std::cout << "," << el->GetLengthX() << "," << el->GetThicknessY() << "," << el->GetThicknessZ() << "\n";
    }
    for (int step = 1; step <= 30; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << "2," << step << "," << sys.GetChTime();
        for (auto& n : nodes) {
            coordinates(n);
            rates(n);
        }
        std::cout << "\n";
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc > 1) {
        ChBuilderBeamANCF_3333 builder;
        run<ChBuilderBeamANCF_3333, ChNodeFEAxyzDD>(builder);
    } else {
        ChBuilderBeamANCF_3243 builder;
        run<ChBuilderBeamANCF_3243, ChNodeFEAxyzDDD>(builder);
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/builder.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/builder"
if [[ $mode == --3333 ]]; then
    "$out/builder" 3333 > "$out/fea-builder-ancf-3333.csv"
else
    "$out/builder" > "$out/fea-builder-ancf.csv"
fi
