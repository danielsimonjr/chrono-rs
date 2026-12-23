#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-node-bushing-step.sh BUILD OUT (shared Chrono_core)
# A cantilever of three ChElementBeamEuler (ChBuilderBeamEuler, circular section of diameter 0.035 m, from the origin to
# (0.75, 0, 0), up Y, node 0 fixed) with a stiff bushing of ChLoadsNodeXYZRot.h between nodes 1 and 3, in a
# ChLoadContainer: ChSystemSMC, gravity (0, 0, -9.81), ChTimestepperEulerImplicitLinearized, ChSolverSparseQR, 50 steps
# of 1/512 s under a constant tip force and torque. Each step uses the finite-difference Jacobian of
# ChLoadCustomMultiple::ComputeJacobian, computed in ChLoadBase::Update.
#   case 0: ChLoadNodeXYZRotNodeXYZRotBushingSpherical, stiffness (1000, 2000, 3000), damping (10, 20, 30)
#   case 1: ChLoadNodeXYZRotNodeXYZRotBushingMate, the same plus rotational stiffness (50, 60, 70), damping (1, 2, 3)
#   cases 2 and 3: cases 0 and 1 without damping, so that the velocity columns of the Jacobian are exactly zero
# The world application frame is at (0.4, 0.05, -0.02), rotated by 0.4 rad about (1, 2, 3).
# Headerless OUT/fea-node-bushing-step.csv, 61 values per row: case, step, time, then per node (4) position,
# rotation wxyz, velocity and angular velocity in node axes, then GetForce and GetTorque of a second load of the same
# law evaluated with ComputeQ at the printed state (the load in the system keeps the state of its last Jacobian
# column).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fea-node-bushing-step.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/step.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/ChBuilderBeam.h"
#include "chrono/fea/ChLoadsNodeXYZRot.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main() {
    std::cout << std::setprecision(17);
    for (int c = 0; c < 4; c++) {
        ChSystemSMC sys;
        sys.SetNumThreads(1, 1, 1);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        sys.SetTimestepper(std::make_shared<ChTimestepperEulerImplicitLinearized>(&sys));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        auto mesh = std::make_shared<ChMesh>();
        auto section = std::make_shared<ChBeamSectionEulerSimple>();
        section->SetAsCircularSection(.035);
        section->SetDensity(1000.);
        section->SetYoungModulus(2e7);
        section->SetShearModulus(8e6);
        section->SetRayleighDamping(0., 0.);
        ChBuilderBeamEuler builder;
        builder.BuildBeam(mesh, section, 3, VNULL, ChVector3d(.75, 0, 0), VECT_Y);
        auto& nodes = builder.GetLastBeamNodes();
        nodes.front()->SetFixed(true);
        sys.Add(mesh);
        ChFrame<> application(ChVector3d(.4, .05, -.02), QuatFromAngleAxis(.4, ChVector3d(1, 2, 3).GetNormalized()));
        ChVector3d k(1000, 2000, 3000), d(10, 20, 30), kr(50, 60, 70), dr(1, 2, 3);
        if (c >= 2)
            d = dr = VNULL;
        // The probe is a second load of the same law, never updated. Clone() cannot make it: the copy shares the raw
        // m_jacobians pointer (ChLoad.h:145) and the destructor of either copy deletes it (ChLoad.cpp:32).
        std::shared_ptr<ChLoadNodeXYZRotNodeXYZRot> bushing, probe;
        for (auto* load : {&bushing, &probe}) {
            if (c % 2 == 0)
                *load = std::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingSpherical>(nodes[1], nodes[3], application, k, d);
            else
                *load = std::make_shared<ChLoadNodeXYZRotNodeXYZRotBushingMate>(nodes[1], nodes[3], application, k, d, kr,
                                                                                dr);
        }
        auto loads = std::make_shared<ChLoadContainer>();
        loads->Add(bushing);
        sys.Add(loads);
        for (int step = 0; step <= 50; step++) {
            if (step == 0) {
                sys.Setup();
                sys.Update();
            } else {
                nodes.back()->SetForce(ChVector3d(1, 2, -1));
                nodes.back()->SetTorque(ChVector3d(.2, -.05, .125));
                sys.DoStepDynamics(1. / 512);
            }
            std::cout << c << ',' << step << ',' << sys.GetChTime();
            for (auto& n : nodes) {
                Put(n->GetPos());
                auto q = n->GetRot();
                std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
                Put(n->GetPosDt());
                Put(n->GetAngVelLocal());
            }
            ChState x(14, nullptr);
            ChStateDelta w(12, nullptr);
            int k = 0;
            for (auto& n : {nodes[1], nodes[3]}) {
                x.segment(7 * k, 3) = n->GetPos().eigen();
                x.segment(7 * k + 3, 4) = n->GetRot().eigen();
                w.segment(6 * k, 3) = n->GetPosDt().eigen();
                w.segment(6 * k + 3, 3) = n->GetAngVelLocal().eigen();
                k++;
            }
            probe->ComputeQ(&x, &w);
            Put(probe->GetForce());
            Put(probe->GetTorque());
            std::cout << '\n';
        }
    }
}
CPP
"$compiler" -std=c++17 -O2 -I"$root/src" -I"$build" -I"$eigen" ${CPATH:+-I"$CPATH"} "$tmp/step.cpp" \
    -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" -o "$tmp/step"
"$tmp/step" > "$out/fea-node-bushing-step.csv"
awk -F, 'NF!=61 || /nan|inf/ {exit 1} END {if (NR!=204) exit 1}' "$out/fea-node-bushing-step.csv"
