#!/usr/bin/env bash
# Usage: bash euler-beam.sh BUILD OUT (shared Chrono_core with FEA).
# Each row is case, step, time, then four nodes (p,q,v,w_local),
# and three elements with end forces in world and torques in material axes.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono_core build}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/euler.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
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
        auto mesh = std::make_shared<ChMesh>();
        auto section = std::make_shared<ChBeamSectionEulerSimple>();
        if (trial)
            section->SetAsRectangularSection(.04, .025);
        else
            section->SetAsCircularSection(.035);
        section->SetDensity(1000.);
        section->SetYoungModulus(2e7);
        section->SetShearModulus(8e6);
        section->SetRayleighDamping(trial ? .004 : 0., trial ? .5 : 0.);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 3, VNULL,
                          trial ? ChVector3d(.5,.25,-.25) : ChVector3d(.75,0,0),
                          trial ? VECT_Z : VECT_Y);
        auto& nodes = builder.GetLastBeamNodes();
        nodes.front()->SetFixed(true);
        sys.Add(mesh);
        for (int step=0; step<=96; ++step) {
            if (!step) {
                sys.Setup();
                sys.Update();
            } else {
                nodes.back()->SetForce(step<=48 ? ChVector3d(1,2,-1) : ChVector3d(-2,-1,.25));
                nodes.back()->SetTorque(step<=48 ? ChVector3d(.2,-.05,.125) : ChVector3d(-.125,.25,0));
                sys.DoStepDynamics(1./512);
            }
            if (step != 1 && step != 49 && step % 8) continue;
            std::cout << trial << ',' << step << ',' << sys.GetChTime();
            for (auto& n : nodes) {
                xyz(n->GetPos());
                auto q=n->GetRot();
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                xyz(n->GetPosDt());
                xyz(n->GetAngVelLocal());
            }
            for (auto& element : builder.GetLastBeamElements()) {
                ChVectorDynamic<> f(12);
                element->ComputeInternalForces(f);
                for (int i=0; i<12; ++i) std::cout << ',' << f(i);
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$out/euler-beam.csv"
awk -F, 'NF!=91 || /nan|inf/ {exit 1} END {if (NR!=30) exit 1}' "$out/euler-beam.csv"
