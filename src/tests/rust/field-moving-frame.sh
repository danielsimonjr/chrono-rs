#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-moving-frame.sh BUILD OUT (Chrono_core with FEA_MULTIPHYSICS)
# Rows: case, step, time, node position and velocity, body position, rotation wxyz,
# velocity and local angular velocity, attachment position in the body, attachment
# position in world coordinates, constraint error, reaction on the node and body
# in link coordinates, reaction moment about the body center in world axes,
# free-node temperature in K (0 without heat) and Newton iterations. SI units throughout.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/moving.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChLinkFieldNode.h"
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

void Run(int id) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
    auto heat = chrono_types::make_shared<ChFieldTemperature>();
    const bool coupled = id == 2;
    if (coupled)
        sys.Add(heat);
    sys.Add(field);
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
    for (const auto& p : {VECT_X, VECT_Y, VECT_Z, VNULL}) {
        auto node = chrono_types::make_shared<ChNodeFEAfieldXYZ>(p);
        bool fixed = nodes.size() != 2;
        field->AddNode(node);
        field->NodeData(node).SetFixed(fixed);
        if (coupled) {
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
    if (coupled) {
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
    } else {
        auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
        model->material = stress;
        model->AddElement(tetra);
        sys.Add(model);
    }

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(2);
    body->SetInertiaXX(ChVector3d(0.4, 0.5, 0.6));
    body->SetPos(ChVector3d(0.5, -0.1, 1.2));
    body->SetRot(QuatFromAngleZ(0.25));
    if (id == 1) {
        body->SetFixed(true);
    } else {
        body->SetPosDt(ChVector3d(0.05, 0., -0.02));
        body->SetAngVelLocal(ChVector3d(0., 0., 0.6));
    }
    sys.AddBody(body);
    auto link = chrono_types::make_shared<ChLinkFieldFrame>();
    link->Initialize(nodes[2], field, body);
    link->SetAttachReferenceInBodyCoords(ChCoordsys<>(link->GetAttachPosition(), QuatFromAngleX(0.3)));
    sys.AddLink(link);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(16);
    stepper->SetAbsTolerances(1e-10);
    sys.Setup();
    sys.Update();
    for (int step = 0; step <= 12; ++step) {
        if (step)
            sys.DoStepDynamics(0.001);
        std::cout << id << ',' << step << ',' << sys.GetChTime();
        Put(tip.GetPos());
        Put(tip.GetPosDt());
        Put(body->GetPos());
        auto q = body->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        Put(body->GetPosDt());
        Put(body->GetAngVelLocal());
        Put(link->GetAttachPosition());
        auto at = link->GetFrameNodeAbs();
        Put(at.GetPos());
        auto c = link->GetConstraintViolation();
        Put(ChVector3d(c(0), c(1), c(2)));
        Put(link->GetReactionOnNode());
        Put(link->GetReactionOnBody());
        Put(Vcross(at.GetPos() - body->GetPos(), at.GetRot().Rotate(link->GetReactionOnBody())));
        std::cout << ',' << (coupled ? heat->NodeData(nodes[2]).T() : 0.) << "," << (step ? stepper->GetNumStepIterations() : 0) << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int id : {0, 1, 2})
        Run(id);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/moving.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/moving"
OMP_NUM_THREADS=1 "$out/moving" > "$out/cpp.csv"
