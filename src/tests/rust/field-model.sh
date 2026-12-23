#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-model.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. A ChFEModelDeformation on a
# ChFieldDisplacement3D inside a ChSystemNSC with ChSolverSparseLU: two
# ChFieldElementHexahedron8 and one ChFieldElementTetrahedron4 on 13
# ChNodeFEAfieldXYZ nodes, the four nodes at x = 0 fixed, automatic gravity
# and a nodal load on the tip node 12. One row per state:
#   case, stage (0 initial, 1 after DoStaticLinear, 2 after a step of
#   EULER_IMPLICIT_LINEARIZED), step, time,
#   positions x[39], velocities v[39], residual F[39] (IntLoadResidual_F
#   of the system at that state, zero at fixed nodes), in node order.
# Case 0: Neo-Hookean E 1e7, nu 0.3, density 800, gravity (0.3, -9.81, 0.5)
#   with 1 point; initial state, then three DoStaticLinear.
# Case 1: parallel Neo-Hookean (E 1e7, nu 0.3) + ViscoNewton (20, 8),
#   density 900, gravity (0, -9.81, 0) with 2 points; 50 steps of 5e-3 s.
# Case 2: St Venant E 2e7, nu 0.25, density 1000 (the compiled default),
#   gravity (0, -9.81, 0) with 1 point; 50 steps of 5e-3 s.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/model.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    for (int kase = 0; kase < 3; ++kase) {
        ChSystemNSC sys;
        auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
        sys.Add(field);
        auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
        sys.Add(model);
        if (kase == 0) {
            auto m = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1e7, 0.3);
            m->SetDensity(800);
            model->material = m;
            model->SetAutomaticGravity(true, ChVector3d(0.3, -9.81, 0.5), 1);
        } else if (kase == 1) {
            auto neo = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1e7, 0.3);
            auto visco = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
            visco->SetVolumetricDamping(20);
            visco->SetDeviatoricDamping(8);
            auto p = chrono_types::make_shared<ChMaterial3DStressParallel>();
            p->SetMaterialA(neo);
            p->SetMaterialB(visco);
            p->SetDensity(900);
            model->material = p;
            model->SetAutomaticGravity(true, ChVector3d(0, -9.81, 0), 2);
        } else {
            model->material = chrono_types::make_shared<ChMaterial3DStressStVenant>(2e7, 0.25, 7800);
            model->SetAutomaticGravity(true, ChVector3d(0, -9.81, 0), 1);
        }
        // Grid nodes (i, j, k) at index 4 i + 2 j + k, slightly distorted, and the tip node 12.
        std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 2; ++j)
                for (int k = 0; k < 2; ++k)
                    nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(
                        ChVector3d(0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j)));
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1.25, 0.15, 0.12)));
        for (auto& n : nodes)
            field->AddNode(n);
        auto id = [](int i, int j, int k) { return 4 * i + 2 * j + k; };
        for (int i = 0; i < 2; ++i) {
            auto h = chrono_types::make_shared<ChFieldElementHexahedron8>();
            h->SetNodes({nodes[id(i, 0, 0)], nodes[id(i + 1, 0, 0)], nodes[id(i + 1, 1, 0)], nodes[id(i, 1, 0)],
                         nodes[id(i, 0, 1)], nodes[id(i + 1, 0, 1)], nodes[id(i + 1, 1, 1)], nodes[id(i, 1, 1)]});
            model->AddElement(h);
        }
        auto t = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        t->SetNodes(nodes[id(2, 1, 0)], nodes[id(2, 0, 0)], nodes[id(2, 0, 1)], nodes[12]);
        model->AddElement(t);
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k)
                field->NodeData(nodes[id(0, j, k)]).SetFixed(true);
        field->NodeData(nodes[12]).SetLoad(ChVector3d(0, -20, 5));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto print = [&](int stage, int step) {
            ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
            R.setZero();
            sys.LoadResidual_F(R, 1.0);
            std::cout << kase << ',' << stage << ',' << step << ',' << sys.GetChTime();
            for (auto& n : nodes) {
                ChVector3d x = field->NodeData(n).GetPos();
                std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
            }
            for (auto& n : nodes) {
                ChVector3d v = field->NodeData(n).GetPosDt();
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
            for (auto& n : nodes) {
                auto& d = field->NodeData(n);
                for (int a = 0; a < 3; ++a)
                    std::cout << ',' << (d.IsFixed() ? 0.0 : R(d.DataGetOffsetVelLevel() + a));
            }
            std::cout << '\n';
        };
        sys.Setup();
        sys.Update();
        print(0, 0);
        if (kase == 0) {
            for (int s = 1; s <= 3; ++s) {
                sys.DoStaticLinear();
                print(1, s);
            }
        } else {
            for (int s = 1; s <= 50; ++s) {
                sys.DoStepDynamics(5e-3);
                print(2, s);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/model.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/model"
"$out/model" > "$out/cpp.csv"
