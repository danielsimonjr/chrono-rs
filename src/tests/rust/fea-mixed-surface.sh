#!/usr/bin/env bash
# Usage: bash fea-mixed-surface.sh BUILD OUT (FEA-enabled shared Chrono_core)
# ChLoad<ChLoaderForceOnSurface> (a ChLoaderUVatomic) loads in a ChLoadContainer of a ChSystemSMC without gravity,
# stepped by ChTimestepperEulerImplicitLinearized with ChSolverSparseLU, 40 steps of 1 ms:
#   nodes 0-3  ChNodeFEAxyzD of one ChElementShellANCF_3423 (0.3 x 0.3, one layer 0.01 of ChMaterialShellANCF density
#              500, E 1e6, nu 0.3, alpha damping 0.01) at (0, 0, 0), (0.3, 0, 0), (0.3, 0.3, 0), (0, 0.3, 0), slopes
#              (0, 0, 1), nodes 0 and 3 fixed;
#   nodes 4-7  ChNodeFEAxyzrot of one ChElementShellReissner4 (one layer 0.01 of density 500,
#              ChElasticityReissnerIsothropic E 1e6, nu 0.3, shear factor 1, torque factor 0.1, Rayleigh damping
#              0.01) at (0.5, 0, 0), (0.8, 0, 0), (0.8, 0.3, 0), (0.5, 0.3, 0), nodes 4 and 7 fixed;
#   loads      on the ANCF shell (0, 0, -3) N at (u, v) = (0.5, -0.25) and (0.5, 0.2, 1) N at (1, 1); on the Reissner
#              shell (0, 1, -2) N at (0.2, 0.4) (SetApplication, SetForce).
# The table, headerless, 17 significant digits:
#   1, node, kind (1 xyzD, 3 xyzrot), the position-level and velocity-level state (initial);
#   2, step, time, the states of nodes 0-7 in order, after the step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/surface.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>

#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChMaterialShellANCF.h"
#include "chrono/fea/ChMaterialShellReissner.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoaderUV.h"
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
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> anodes;
    for (const Vec& p : {Vec(0, 0, 0), Vec(0.3, 0, 0), Vec(0.3, 0.3, 0), Vec(0, 0.3, 0)}) {
        anodes.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(p, Vec(0, 0, 1)));
        mesh->AddNode(anodes.back());
    }
    anodes[0]->SetFixed(true);
    anodes[3]->SetFixed(true);
    auto amat = chrono_types::make_shared<ChMaterialShellANCF>(500, 1e6, 0.3);
    auto ancf = chrono_types::make_shared<ChElementShellANCF_3423>();
    ancf->SetNodes(anodes[0], anodes[1], anodes[2], anodes[3]);
    ancf->SetDimensions(0.3, 0.3);
    ancf->AddLayer(0.01, 0, amat);
    ancf->SetAlphaDamp(0.01);
    mesh->AddElement(ancf);

    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rnodes;
    for (const Vec& p : {Vec(0.5, 0, 0), Vec(0.8, 0, 0), Vec(0.8, 0.3, 0), Vec(0.5, 0.3, 0)}) {
        rnodes.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QUNIT)));
        mesh->AddNode(rnodes.back());
    }
    rnodes[0]->SetFixed(true);
    rnodes[3]->SetFixed(true);
    auto iso = chrono_types::make_shared<ChElasticityReissnerIsothropic>(1e6, 0.3, 1.0, 0.1);
    auto damping = chrono_types::make_shared<ChDampingReissnerRayleigh>(iso, 0.01);
    auto rmat = chrono_types::make_shared<ChMaterialShellReissner>(iso, nullptr, damping);
    rmat->SetDensity(500.);
    auto reissner = chrono_types::make_shared<ChElementShellReissner4>();
    reissner->SetNodes(rnodes[0], rnodes[1], rnodes[2], rnodes[3]);
    reissner->AddLayer(0.01, 0., rmat);
    mesh->AddElement(reissner);
    sys.Add(mesh);

    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto add = [&](std::shared_ptr<ChLoadableUV> loadable, double u, double v, Vec force) {
        auto loader = chrono_types::make_shared<ChLoaderForceOnSurface>(loadable);
        loader->SetApplication(u, v);
        loader->SetForce(force);
        loads->Add(chrono_types::make_shared<ChLoad>(loader));
    };
    add(ancf, 0.5, -0.25, Vec(0, 0, -3));
    add(ancf, 1, 1, Vec(0.5, 0.2, 1));
    add(reissner, 0.2, 0.4, Vec(0, 1, -2));

    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto states = [&](int which) {
        for (size_t i = 0; i < anodes.size(); i++) {
            if (which >= 0 && (int)i != which)
                continue;
            if (which >= 0)
                std::cout << "1," << i << ",1";
            put(anodes[i]->GetPos());
            put(anodes[i]->GetSlope1());
            put(anodes[i]->GetPosDt());
            put(anodes[i]->GetSlope1Dt());
            if (which >= 0)
                std::cout << "\n";
        }
        for (size_t i = 0; i < rnodes.size(); i++) {
            if (which >= 0 && (int)i + 4 != which)
                continue;
            if (which >= 0)
                std::cout << "1," << i + 4 << ",3";
            put(rnodes[i]->GetPos());
            put(rnodes[i]->GetRot());
            put(rnodes[i]->GetPosDt());
            put(rnodes[i]->GetAngVelLocal());
            if (which >= 0)
                std::cout << "\n";
        }
    };
    for (int i = 0; i < 8; i++)
        states(i);
    for (int step = 1; step <= 40; step++) {
        sys.DoStepDynamics(1e-3);
        std::cout << "2," << step << "," << sys.GetChTime();
        states(-1);
        std::cout << "\n";
    }
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/surface.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/surface"
"$out/surface" > "$out/fea-mixed-surface.csv"
