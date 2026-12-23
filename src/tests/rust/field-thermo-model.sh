#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-thermo-model.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. The mesh of field-model.sh (two
# ChFieldElementHexahedron8 and one ChFieldElementTetrahedron4 with
# quadrature order 2 on 13 ChNodeFEAfieldXYZ nodes) in a ChSystemNSC with
# ChSolverSparseLU and ChTimestepperEulerImplicit.
# Case 0: ChFEModelThermal on a ChFieldTemperature with
#   ChMaterial3DThermalNonlinear (k and c curves, density 7800); all nodes
#   at 300 K, the four nodes at x = 0 fixed at 400 K, 80 W on node 12;
#   20 steps of 30 s with 10 iterations and abstolS 1e-7.
# Case 1: ChFEModelThermoDeformation on a ChFieldTemperature and a
#   ChFieldDisplacement3D with a ChMaterial3DThermalStress of Neo-Hookean
#   E 1e7, nu 0.3, ChMaterial3DThermalLinear k 40, c 500, SetDensity 900,
#   expansion 2e-4 1/K, rest 300 K; the four nodes at x = 0 fixed in both
#   fields (at 350 K), gravity (0, -9.81, 0) with 1 point, a force
#   (0, -50, 20) N and 40 W on node 12; 30 steps of 0.05 s with 10
#   iterations and abstolS 1e-6.
# Case 2: case 1 with a parallel Neo-Hookean + ViscoNewton (20, 8) stress
#   law and the default settings (6 iterations, abstolS 1e-10); 10 steps.
# Rows of a state: case, 0 (initial) or 3 (after a step), step, time,
#   iterations, converged, temperatures T[13], heat residual Q[13]
#   (IntLoadResidual_F of the temperature field, zero at fixed nodes), then
#   for cases 1 and 2 positions x[39], velocities v[39] and residual F[39].
# After case 1: three rows case, 5, k, time, 0, 0 and the 16 x 16 matrix
#   ElementComputeKRMmatrices of the tetrahedron, row-major in the element
#   order [T1..T4, x1..x4], with (K, R, M) factors (1,0,0), (0,1,0), (0,0,1).
# The deciding Newton norms go to stderr.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/thermo.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalNonlinear.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    for (int kase = 0; kase < 3; ++kase) {
        ChSystemNSC sys;
        auto tfield = chrono_types::make_shared<ChFieldTemperature>();
        sys.Add(tfield);
        std::shared_ptr<ChFieldDisplacement3D> dfield;
        std::shared_ptr<ChFEModelThermal> thermal;
        std::shared_ptr<ChFEModelThermoDeformation> thermo;
        if (kase == 0) {
            thermal = chrono_types::make_shared<ChFEModelThermal>(tfield);
            auto m = chrono_types::make_shared<ChMaterial3DThermalNonlinear>();
            auto k = chrono_types::make_shared<ChFunctionInterp>();
            for (auto [x, y] : std::vector<std::pair<double, double>>{{250, 40}, {350, 55}, {450, 50}})
                k->AddPoint(x, y);
            auto c = chrono_types::make_shared<ChFunctionInterp>();
            for (auto [x, y] : std::vector<std::pair<double, double>>{{250, 450}, {380, 520}, {500, 500}})
                c->AddPoint(x, y);
            m->SetThermalConductivity(k);
            m->SetSpecificHeatCapacity(c);
            m->SetDensity(7800);
            thermal->material = m;
            sys.Add(thermal);
        } else {
            dfield = chrono_types::make_shared<ChFieldDisplacement3D>();
            sys.Add(dfield);
            thermo = chrono_types::make_shared<ChFEModelThermoDeformation>(tfield, dfield);
            auto ts = thermo->material_thermalstress;
            auto neo = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1e7, 0.3);
            if (kase == 1) {
                ts->material_stress = neo;
            } else {
                auto visco = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
                visco->SetVolumetricDamping(20);
                visco->SetDeviatoricDamping(8);
                auto p = chrono_types::make_shared<ChMaterial3DStressParallel>();
                p->SetMaterialA(neo);
                p->SetMaterialB(visco);
                ts->material_stress = p;
            }
            auto lin = chrono_types::make_shared<ChMaterial3DThermalLinear>();
            lin->SetThermalConductivity(40);
            lin->SetSpecificHeatCapacity(500);
            ts->material_thermal = lin;
            ts->SetDensity(900);
            ts->SetThermalExpansionCoefficient(2e-4);
            ts->SetRestTemperature(300);
            thermo->SetAutomaticGravity(true, ChVector3d(0, -9.81, 0), 1);
            sys.Add(thermo);
        }
        std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 2; ++j)
                for (int k = 0; k < 2; ++k)
                    nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(
                        ChVector3d(0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j)));
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1.25, 0.15, 0.12)));
        for (auto& n : nodes) {
            tfield->AddNode(n);
            tfield->NodeData(n).T() = 300;
            if (dfield)
                dfield->AddNode(n);
        }
        auto id = [](int i, int j, int k) { return 4 * i + 2 * j + k; };
        std::vector<std::shared_ptr<ChFieldElement>> elements;
        for (int i = 0; i < 2; ++i) {
            auto h = chrono_types::make_shared<ChFieldElementHexahedron8>();
            h->SetNodes({nodes[id(i, 0, 0)], nodes[id(i + 1, 0, 0)], nodes[id(i + 1, 1, 0)], nodes[id(i, 1, 0)],
                         nodes[id(i, 0, 1)], nodes[id(i + 1, 0, 1)], nodes[id(i + 1, 1, 1)], nodes[id(i, 1, 1)]});
            elements.push_back(h);
        }
        auto t = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        t->SetNodes(nodes[id(2, 1, 0)], nodes[id(2, 0, 0)], nodes[id(2, 0, 1)], nodes[12]);
        t->SetQuadratureOrder(2);
        elements.push_back(t);
        for (auto& e : elements) {
            if (thermal)
                thermal->AddElement(e);
            else
                thermo->AddElement(e);
        }
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k) {
                auto& d = tfield->NodeData(nodes[id(0, j, k)]);
                d.T() = kase == 0 ? 400 : 350;
                d.SetFixed(true);
                if (dfield)
                    dfield->NodeData(nodes[id(0, j, k)]).SetFixed(true);
            }
        tfield->NodeData(nodes[12]).Load()(0) = kase == 0 ? 80 : 40;
        if (dfield)
            dfield->NodeData(nodes[12]).SetLoad(ChVector3d(0, -50, 20));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
        int iters = kase == 2 ? 6 : 10;
        double tol = kase == 0 ? 1e-7 : (kase == 1 ? 1e-6 : 1e-10);
        stepper->SetMaxIters(iters);
        stepper->SetAbsTolerances(tol);
        stepper->SetVerbose(true);
        auto print = [&](int kind, int step, int n, int converged) {
            ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
            R.setZero();
            sys.LoadResidual_F(R, 1.0);
            std::cout << kase << ',' << kind << ',' << step << ',' << sys.GetChTime() << ',' << n << ',' << converged;
            for (auto& n : nodes)
                std::cout << ',' << tfield->NodeData(n).T();
            for (auto& n : nodes) {
                auto& d = tfield->NodeData(n);
                std::cout << ',' << (d.IsFixed() ? 0.0 : R(d.DataGetOffsetVelLevel()));
            }
            if (dfield) {
                for (auto& n : nodes) {
                    ChVector3d x = dfield->NodeData(n).GetPos();
                    std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
                }
                for (auto& n : nodes) {
                    ChVector3d v = dfield->NodeData(n).GetPosDt();
                    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
                }
                for (auto& n : nodes) {
                    auto& d = dfield->NodeData(n);
                    for (int a = 0; a < 3; ++a)
                        std::cout << ',' << (d.IsFixed() ? 0.0 : R(d.DataGetOffsetVelLevel() + a));
                }
            }
            std::cout << '\n';
        };
        sys.Setup();
        sys.Update();
        print(0, 0, 0, 0);
        double dt = kase == 0 ? 30 : 0.05;
        int steps = kase == 0 ? 20 : (kase == 1 ? 30 : 10);
        for (int s = 1; s <= steps; ++s) {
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
            print(3, s, n, n < iters ? 1 : 0);
        }
        if (kase == 1) {
            for (int k = 0; k < 3; ++k) {
                ChMatrixDynamic<> H(16, 16);
                H.setZero();
                thermo->ElementComputeKRMmatrices(t, thermo->ElementData(t), H, k == 0, k == 1, k == 2);
                std::cout << kase << ",5," << k << ',' << sys.GetChTime() << ",0,0";
                for (int i = 0; i < 16; ++i)
                    for (int j = 0; j < 16; ++j)
                        std::cout << ',' << H(i, j);
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/thermo.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/thermo"
"$out/thermo" > "$out/cpp.csv"
