#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-newton.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. The mesh of field-model.sh (a
# ChFEModelDeformation over two ChFieldElementHexahedron8 and one
# ChFieldElementTetrahedron4 on 13 ChNodeFEAfieldXYZ nodes of one
# ChFieldDisplacement3D, the four nodes at x = 0 fixed, automatic gravity and
# a nodal load on node 12) in a ChSystemNSC with ChSolverSparseLU, solved by
# the Newton loops: ChStaticNonLinearAnalysis and ChTimestepperEulerImplicit.
# One row per state:
#   case, kind (0 initial, 1 DoStaticNonlinear with the correction test,
#   2 ChStaticNonLinearAnalysis with SetResidualTolerance, 3 a step of
#   EULER_IMPLICIT), step, time, max iterations, tolerance (residual
#   tolerance of kind 2, abstolS of kind 3, 0 otherwise), load on node 12
#   [3], iterations (solves of the call), converged (1 or 0), terminated
#   steps so far (kind 3), positions x[39], velocities v[39], residual
#   F[39] (IntLoadResidual_F of the system, zero at fixed nodes).
# The norms that decide each Newton test go to stderr, to check their
# distance from the threshold.
# Case 0: Neo-Hookean E 1e6, nu 0.3, density 800, gravity (0.3, -9.81, 0.5)
#   with 1 point; static solves with changing loads and limits.
# Case 1: parallel Neo-Hookean (E 1e7, nu 0.3) + ViscoNewton (20, 8),
#   density 900, gravity (0, -9.81, 0) with 2 points; 30 steps of 1e-2 s
#   with the default settings (6 iterations, abstolS 1e-10).
# Case 2: St Venant E 2e7, nu 0.25, density 1000 (the compiled default),
#   gravity (0, -9.81, 0) with 1 point; abstolS 1e-6, 8 iterations, 30
#   steps of 5e-3 s.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/newton.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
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
#include "chrono/timestepper/ChStaticAnalysis.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

// Runs f with std::cout captured; returns {solves, converged} from the
// verbose lines of ChStaticNonLinearAnalysis and copies them to stderr.
template <class F>
std::pair<int, int> captured(F f, bool residual_mode) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    std::istringstream lines(text.str());
    std::string line;
    int printed = 0, converged = 0;
    while (std::getline(lines, line)) {
        if (line.find("--- Nonlinear statics iteration") != std::string::npos) {
            ++printed;
            std::cerr << line << '\n';
        }
        if (line.find("+++ Newton procedure converged") != std::string::npos)
            converged = 1;
    }
    // The residual test prints before the solve: a passing test adds a line.
    return {residual_mode && converged ? printed - 1 : printed, converged};
}

int main() {
    std::cout << std::setprecision(17);
    std::cerr << std::setprecision(6);
    for (int kase = 0; kase < 3; ++kase) {
        ChSystemNSC sys;
        auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
        sys.Add(field);
        auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
        sys.Add(model);
        ChVector3d load(0, -200, 50);
        if (kase == 0) {
            auto m = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1e6, 0.3);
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
            load = ChVector3d(0, -2000, 500);
        } else {
            model->material = chrono_types::make_shared<ChMaterial3DStressStVenant>(2e7, 0.25, 7800);
            model->SetAutomaticGravity(true, ChVector3d(0, -9.81, 0), 1);
            load = ChVector3d(0, -5000, 1000);
        }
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
        field->NodeData(nodes[12]).SetLoad(load);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
        auto print = [&](int kind, int step, int max_iters, double tol, int iters, int converged) {
            ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
            R.setZero();
            sys.LoadResidual_F(R, 1.0);
            std::cout << kase << ',' << kind << ',' << step << ',' << sys.GetChTime() << ',' << max_iters << ',' << tol
                      << ',' << load.x() << ',' << load.y() << ',' << load.z() << ',' << iters << ',' << converged << ','
                      << stepper->GetNumTerminated();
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
        print(0, 0, 0, 0, 0, 0);
        if (kase == 0) {
            // {kind, max iterations, residual tolerance, load}
            struct Stage {
                int kind;
                int iters;
                double tol;
                ChVector3d load;
            };
            std::vector<Stage> stages = {
                {1, 10, 0, ChVector3d(0, -200, 50)},  {1, 2, 0, ChVector3d(0, -320, 90)},
                {1, 0, 0, ChVector3d(0, -320, 90)},   {1, 10, 0, ChVector3d(0, -320, 90)},
                {2, 30, 1e-6, ChVector3d(20, -100, 30)}, {2, 3, 1e-6, ChVector3d(0, -260, 0)},
                {2, 30, 55, ChVector3d(0, -200, 0)},
            };
            int step = 0;
            for (auto& s : stages) {
                ++step;
                load = s.load;
                field->NodeData(nodes[12]).SetLoad(load);
                std::cerr << "case 0 stage " << step << '\n';
                std::pair<int, int> r;
                if (s.kind == 1) {
                    r = captured([&] { sys.DoStaticNonlinear(s.iters, true); }, false);
                } else {
                    ChStaticNonLinearAnalysis analysis;
                    analysis.SetMaxIterations(s.iters);
                    analysis.SetResidualTolerance(s.tol);
                    analysis.SetVerbose(true);
                    r = captured([&] { sys.DoStaticAnalysis(analysis); }, true);
                }
                print(s.kind, step, s.iters, s.tol, r.first, r.second);
            }
        } else {
            double dt = kase == 1 ? 1e-2 : 5e-3;
            int iters = kase == 1 ? 6 : 8;
            double tol = kase == 1 ? 1e-10 : 1e-6;
            stepper->SetMaxIters(iters);
            stepper->SetAbsTolerances(tol);
            stepper->SetVerbose(true);
            for (int s = 1; s <= 30; ++s) {
                std::ostringstream text;
                auto* old = std::cout.rdbuf(text.rdbuf());
                sys.DoStepDynamics(dt);
                std::cout.rdbuf(old);
                std::istringstream lines(text.str());
                std::string line;
                while (std::getline(lines, line))
                    if (line.find("Euler iteration") != std::string::npos)
                        std::cerr << "case " << kase << " step " << s << line << '\n';
                int n = stepper->GetNumStepIterations();
                print(3, s, iters, tol, n, n < iters ? 1 : 0);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/newton.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/newton"
"$out/newton" > "$out/cpp.csv"
