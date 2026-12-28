#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-thermal-shared.sh BUILD OUT
# Columns: step, time, consistent apex temperature (K), heat flux (W/m²),
# position (m), velocity (m/s) and lumped apex temperature (K).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/thermal.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;

void Put(const ChVector3d& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
    auto heat = chrono_types::make_shared<ChFieldTemperature>();
    sys.Add(heat);
    sys.Add(field);
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
    for (const auto& p : {VECT_X, VECT_Y, VECT_Z, VNULL}) {
        auto node = chrono_types::make_shared<ChNodeFEAfieldXYZ>(p);
        bool fixed = nodes.size() != 2;
        field->AddNode(node);
        field->NodeData(node).SetFixed(fixed);
        {
            heat->AddNode(node);
            auto& d = heat->NodeData(node);
            d.T() = fixed ? 300 : 305;
            d.SetFixed(fixed);
            if (!fixed)
                d.Load()(0) = 2000;
        }
        nodes.push_back(node);
    }
    auto& tip = field->NodeData(nodes[2]);
    tip.SetLoad(ChVector3d(0, 1200, 500));
    auto tetra = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    tetra->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    tetra->SetQuadratureOrder(2);
    auto stress = chrono_types::make_shared<ChMaterial3DStressStVenant>(2e6, 0.25, 1000);
    auto model = chrono_types::make_shared<ChFEModelThermoDeformation>(heat, field);
    auto material = model->material_thermalstress;
    material->material_stress = stress;
    auto thermal = chrono_types::make_shared<ChMaterial3DThermalLinear>();
    thermal->SetThermalConductivity(40);
    thermal->SetSpecificHeatCapacity(50);
    material->material_thermal = thermal;
    material->SetDensity(1000);
    material->SetThermalExpansionCoefficient(2e-4);
    material->SetRestTemperature(300);
    model->AddElement(tetra);
    sys.Add(model);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(16);
    stepper->SetAbsTolerances(1e-10);
    sys.Setup();
    sys.Update();

    // The original scalar element uses a lumped thermal capacity.
    ChSystemNSC lumped;
    lumped.SetSolverType(ChSolver::Type::SPARSE_LU);
    lumped.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto mesh = chrono_types::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    std::vector<std::shared_ptr<ChNodeFEAxyzP>> scalar;
    for (const auto& p : {VECT_X, VECT_Y, VECT_Z, VNULL}) {
        auto node = chrono_types::make_shared<ChNodeFEAxyzP>(p);
        bool fixed = scalar.size() != 2;
        node->SetFieldVal(fixed ? 300 : 305);
        node->SetFixed(fixed);
        if (!fixed)
            node->SetLoad(2000);
        mesh->AddNode(node);
        scalar.push_back(node);
    }
    auto cell = chrono_types::make_shared<ChElementTetraCorot_4_P>();
    auto solid = chrono_types::make_shared<ChContinuumThermal>();
    solid->SetThermalConductivity(40);
    solid->SetDensity(1000);
    solid->SetSpecificHeatCapacity(50);
    cell->SetNodes(scalar[0], scalar[1], scalar[2], scalar[3]);
    cell->SetMaterial(solid);
    mesh->AddElement(cell);
    lumped.Add(mesh);
    lumped.Setup();
    for (int step = 1; step <= 12; ++step) {
        if (!sys.DoStepDynamics(0.001) || stepper->GetNumTerminated() || !lumped.DoStepDynamics(0.001))
            return 1;
        auto& data = model->ElementData(tetra);
        ChVectorDynamic<> loads;
        model->ElementComputeInternalLoads(tetra, data, loads);
        std::cout << step << ',' << sys.GetChTime() << ',' << heat->NodeData(nodes[2]).T();
        Put(data.matpoints_data_aux[0].q_flux);
        Put(tip.GetPos());
        Put(tip.GetPosDt());
        std::cout << ',' << scalar[2]->GetFieldVal() << '\n';
    }
}

CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/thermal.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/thermal"
OMP_NUM_THREADS=1 "$out/thermal" > "$out/cpp.csv"
