#!/usr/bin/env bash
# Usage: bash ancf-cable.sh BUILD OUT (shared Chrono_core with FEA).
# Each row is case, step, time, root reaction xyz, then for each node
# position, slope, linear velocity and slope rate (all world xyz).
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/ancf.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
using namespace chrono;
using namespace chrono::fea;

void xyz(ChVector3d p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

int main() {
    std::cout << std::setprecision(17);
    for (int trial : {0, 1}) {
        ChSystemSMC sys;
        sys.SetNumThreads(1, 1, 1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        auto ground = std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.Add(ground);
        auto mesh = std::make_shared<ChMesh>();
        auto section = std::make_shared<ChBeamSectionCableANCF>();
        section->SetDiameter(.08);
        section->SetDensity(1000);
        section->SetYoungModulus(100000);
        std::array<std::shared_ptr<ChNodeFEAxyzD>, 4> nodes;
        for (int i=0; i<4; ++i) {
            nodes[i] = std::make_shared<ChNodeFEAxyzD>(ChVector3d(.25*i,0,0), VECT_X);
            mesh->AddNode(nodes[i]);
            if (i) {
                auto element = std::make_shared<ChElementCableANCF>();
                element->SetNodes(nodes[i-1], nodes[i]);
                element->SetSection(section);
                if (trial) element->SetAlphaDamp(.005);
                mesh->AddElement(element);
            }
        }
        nodes[0]->SetSlope1Fixed(true);
        sys.Add(mesh);
        auto support = std::make_shared<ChLinkNodeFrame>();
        support->Initialize(nodes[0], ground);
        sys.Add(support);
        for (int step=1; step<=96; ++step) {
            if (trial) nodes[3]->SetForce(step<=48 ? ChVector3d(1,2,-1) : ChVector3d(0,-1,0));
            sys.DoStepDynamics(1./512);
            if (step != 1 && step % 4) continue;
            std::cout << trial << ',' << step << ',' << sys.GetChTime();
            xyz(support->GetReactionOnNode());
            for (const auto& n : nodes) {
                xyz(n->GetPos()); xyz(n->GetSlope1()); xyz(n->GetPosDt()); xyz(n->GetSlope1Dt());
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/ancf-cable.csv"
awk -F, 'NF!=54 || /nan|inf/ {exit 1} END {if (NR!=50) exit 1}' "$out/ancf-cable.csv"
