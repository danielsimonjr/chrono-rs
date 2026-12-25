#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-thermo-plastic.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. The point data of
# ChFEModelThermoDeformation: a ChMaterial3DThermalStress whose stress part
# is the plastic material of field-point-data.sh with the tangent of its
# return map (the class text is taken from that script), so that
# ChMaterial3DThermalStress::CreateMaterialPointData makes the data and
# ChFEModelThermoDeformation::PointUpdateEndStep commits it.
# Case 1: the mesh of field-model.sh (two ChFieldElementHexahedron8 and one
#   ChFieldElementTetrahedron4 with quadrature order 2 on 13 nodes) in a
#   ChSystemNSC with ChSolverSparseLU and ChTimestepperEulerImplicit;
#   plastic E 2e7, nu 0.3, elastic yield 5e-3, SetDensity 900,
#   ChMaterial3DThermalLinear k 40, c 500, expansion 2e-4 1/K, rest 300 K;
#   nodes start at 300 K, the four nodes at x = 0 fixed in both fields (at
#   350 K), force (0, -800, 100) N on node 10, released after step 6, 40 W
#   on node 12; 12 steps of 0.01 s with 10 iterations and abstolS 1e-6.
#   Rows: 1, step, time, iterations, converged, temperatures T[13],
#   positions x[39], velocities v[39], then per element (8, 8 and 4
#   points) and point the committed plastic strain [6] xx yy zz xy yz xz
#   with engineering shear.
# Case 2: ChMaterial3DThermalStress alone: 1 where CreateMaterialPointData
#   of the plastic part gives data, 1 where that of a Neo-Hookean part gives
#   none, then the committed strain [6] before and after
#   ComputeUpdateEndStep on data whose trial strain is (1, 2, 3, 4, 5, 6)
#   1e-3 (engineering shear, same order).
# Case 3: the private ComputeB of the coupled model for n = 4 and n = 8
#   nodes: 3, n, dNdX (3 n, node by node), F (9, row-major), B (9 rows of
#   4 n, row-major).
# The Newton norms that decide each step go to stderr.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
sed -n '/^class PlasticData/,/^\/\/ Plastic leaves/p' "$(dirname "$0")/field-point-data.sh" > "$out/plastic.inc"
grep -q 'class PlasticStress' "$out/plastic.inc"
cat > "$out/plastic.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/ChContinuumMaterial.h"
#include "chrono/fea/multiphysics/ChFEModel.h"
#define private public
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#undef private
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

#include "plastic.inc"

void PutStrain(const ChStrainTensor<>& e) {
    std::cout << ',' << e.XX() << ',' << e.YY() << ',' << e.ZZ() << ',' << 2 * e.GetXY() << ',' << 2 * e.GetYZ() << ','
              << 2 * e.GetXZ();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    auto tfield = chrono_types::make_shared<ChFieldTemperature>();
    auto dfield = chrono_types::make_shared<ChFieldDisplacement3D>();
    sys.Add(tfield);
    sys.Add(dfield);
    auto model = chrono_types::make_shared<ChFEModelThermoDeformation>(tfield, dfield);
    auto ts = model->material_thermalstress;
    auto plastic = chrono_types::make_shared<PlasticStress>(2e7, 0.3, 900, 5e-3);
    ts->material_stress = plastic;
    auto lin = chrono_types::make_shared<ChMaterial3DThermalLinear>();
    lin->SetThermalConductivity(40);
    lin->SetSpecificHeatCapacity(500);
    ts->material_thermal = lin;
    ts->SetDensity(900);
    ts->SetThermalExpansionCoefficient(2e-4);
    ts->SetRestTemperature(300);
    sys.Add(model);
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
    for (auto& e : elements)
        model->AddElement(e);
    for (int n = 0; n < 4; ++n) {
        tfield->NodeData(nodes[n]).T() = 350;
        tfield->NodeData(nodes[n]).SetFixed(true);
        dfield->NodeData(nodes[n]).SetFixed(true);
    }
    tfield->NodeData(nodes[12]).Load()(0) = 40;
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(10);
    stepper->SetAbsTolerances(1e-6);
    stepper->SetVerbose(true);
    for (int s = 1; s <= 12; ++s) {
        dfield->NodeData(nodes[10]).SetLoad(s <= 6 ? ChVector3d(0, -800, 100) : ChVector3d(0, 0, 0));
        std::ostringstream text;
        auto* old = std::cout.rdbuf(text.rdbuf());
        sys.DoStepDynamics(0.01);
        std::cout.rdbuf(old);
        std::istringstream lines(text.str());
        std::string line;
        while (std::getline(lines, line))
            if (line.find("Euler iteration") != std::string::npos)
                std::cerr << "step " << s << line << '\n';
        int n = stepper->GetNumStepIterations();
        std::cout << 1 << ',' << s << ',' << sys.GetChTime() << ',' << n << ',' << (n < 10);
        for (auto& node : nodes)
            std::cout << ',' << tfield->NodeData(node).T();
        for (auto& node : nodes) {
            ChVector3d x = dfield->NodeData(node).GetPos();
            std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
        }
        for (auto& node : nodes) {
            ChVector3d v = dfield->NodeData(node).GetPosDt();
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        for (auto& e : elements)
            for (auto& point : model->ElementData(e).matpoints_data)
                PutStrain(dynamic_cast<PlasticData&>(*point).committed);
        std::cout << '\n';
    }

    auto data = ts->CreateMaterialPointData();
    auto* point = dynamic_cast<PlasticData*>(data.get());
    ts->material_stress = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1e7, 0.3);
    std::cout << 2 << ',' << (point != nullptr) << ',' << (ts->CreateMaterialPointData() == nullptr);
    ts->material_stress = plastic;
    point->trial.XX() = 1e-3;
    point->trial.YY() = 2e-3;
    point->trial.ZZ() = 3e-3;
    point->trial.SetXY(0.5 * 4e-3);
    point->trial.SetYZ(0.5 * 5e-3);
    point->trial.SetXZ(0.5 * 6e-3);
    PutStrain(point->committed);
    ts->ComputeUpdateEndStep(point, nullptr, 0.0);
    PutStrain(point->committed);
    std::cout << '\n';

    for (int n : {4, 8}) {
        ChMatrixDynamic<> B(9, 4 * n), G(3, n), F(3, 3);
        for (int i = 0; i < n; ++i)
            for (int a = 0; a < 3; ++a)
                G(a, i) = 0.25 * a - 0.75 * i + 0.125 * a * i * i + 1;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                F(i, j) = (i == j) + 0.125 * i - 0.0625 * j + 0.25 * i * j;
        model->ComputeB(B, G, F, n);
        std::cout << 3 << ',' << n;
        for (int i = 0; i < n; ++i)
            for (int a = 0; a < 3; ++a)
                std::cout << ',' << G(a, i);
        for (int i = 0; i < 9; ++i)
            std::cout << ',' << F(i / 3, i % 3);
        for (int i = 0; i < 9; ++i)
            for (int j = 0; j < 4 * n; ++j)
                std::cout << ',' << B(i, j);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DCONSISTENT_TANGENT -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/plastic.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/plastic"
"$out/plastic" > "$out/cpp.csv"
