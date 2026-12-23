#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-links.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. ChLinkField and
# ChLinkFieldField on the temperature field of a ChFEModelThermal: a
# ChBuilderVolumeBox of 2 x 1 x 1 hexahedra, 0.4 x 0.2 x 0.2 m (12 nodes,
# x index slowest), k 45, c 480, density 7800, every node at 300 K, no
# fixed node, ChLoaderHeatFlux 1500 W/m^2 (2 points) on the x high faces.
# Links: link 0 holds node 0 at ChFunctionRamp(320, 0.5); link 1 holds node
# 11 at SetOffset(290); link 2 keeps T(node 5) - T(node 6) = SetOffset(4).
# Six EULER_IMPLICIT steps of 10 s (10 iterations, abstolS 1e-6). One row
# per state: step, time, iterations, converged, T[12], react of the three
# links, GetReactionOnNode of link 0, GetReactionOnNode1 and
# GetReactionOnNode2 of link 2, GetConstraintViolation of the three links.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/links.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/multiphysics/ChBuilderVolume.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChLinkFieldNode.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    ChBuilderVolumeBox builder;
    builder.BuildVolume(ChFramed(), 2, 1, 1, 0.4, 0.2, 0.2);
    auto& nodes = builder.nodes.list();
    ChSystemNSC sys;
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    sys.Add(field);
    auto model = chrono_types::make_shared<ChFEModelThermal>(field);
    auto m = chrono_types::make_shared<ChMaterial3DThermalLinear>();
    m->SetThermalConductivity(45);
    m->SetSpecificHeatCapacity(480);
    m->SetDensity(7800);
    model->material = m;
    sys.Add(model);
    builder.AddToModel(model);
    for (auto& n : nodes)
        field->NodeData(n).T() = 300;
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    for (auto& f : builder.faces_x_hi) {
        auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(f, field);
        auto l = chrono_types::make_shared<ChLoaderHeatFlux>(surface);
        l->SetSurfaceHeatFlux(1500);
        l->SetIntegrationPoints(2);
        container->Add(chrono_types::make_shared<ChLoad>(l));
    }
    auto hold = chrono_types::make_shared<ChLinkField>();
    hold->Initialize(nodes[0], field);
    hold->SetOffset(chrono_types::make_shared<ChFunctionRamp>(320, 0.5));
    sys.Add(hold);
    auto cold = chrono_types::make_shared<ChLinkField>();
    cold->Initialize(nodes[11], field);
    cold->SetOffset(290);
    sys.Add(cold);
    auto pair = chrono_types::make_shared<ChLinkFieldField>();
    pair->Initialize(nodes[5], field, nodes[6], field);
    pair->SetOffset(4);
    sys.Add(pair);

    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(10);
    stepper->SetAbsTolerances(1e-6);
    auto print = [&](int step, int n, int converged) {
        std::cout << step << ',' << sys.GetChTime() << ',' << n << ',' << converged;
        for (auto& node : nodes)
            std::cout << ',' << field->NodeData(node).T();
        // GetReaction1 is private in the links and public in ChLinkBase.
        for (auto* l : {(ChLinkBase*)hold.get(), (ChLinkBase*)cold.get(), (ChLinkBase*)pair.get()})
            std::cout << ',' << l->GetReaction1().force.x();
        std::cout << ',' << hold->GetReactionOnNode() << ',' << pair->GetReactionOnNode1() << ','
                  << pair->GetReactionOnNode2();
        for (auto* l : {(ChLinkBase*)hold.get(), (ChLinkBase*)cold.get(), (ChLinkBase*)pair.get()})
            std::cout << ',' << l->GetConstraintViolation()(0);
        std::cout << '\n';
    };
    sys.Setup();
    sys.Update();
    print(0, 0, 0);
    for (int s = 1; s <= 6; ++s) {
        sys.DoStepDynamics(10);
        int n = stepper->GetNumStepIterations();
        print(s, n, n < 10 ? 1 : 0);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/links.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/links"
"$out/links" > "$out/cpp.csv"
