#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-builder.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. ChBuilderVolumeBox (cells 0)
# and ChBuilderVolumeBoxTetra (cells 1) on a box of 3 x 2 x 2 layers,
# 0.6 x 0.3 x 0.2 m, placed by a frame at (0.1, -0.2, 0.3) rotated 0.4 rad
# about (1, 2, 2), added to a ChFEModelThermal with AddToModel, and the
# face search of ChSurfaceOfModel. Node indices are positions in
# nodes.list(). Rows by kind:
#   1, cells, node, x, y, z;
#   2, cells, element, node indices (8 or 4), in elements.list() order;
#   3, cells, side (x lo, x hi, y lo, y hi, z lo, z hi), node indices of
#     each face of the side list (GetNode order, 4 or 3);
#   4, cells, node indices of each face of AddFacesFromNodeSet with the
#     nodes of the x high side (the class visits its element map in no
#     fixed order);
#   5, cells, node indices of each face of AddFacesFromBoundary (the same);
#   7, cells, 1 when Getmodel of a ChSurfaceOfModel made without a model is
#     null, 1 when it is the model after Setmodel, then the size of GetFaces
#     after AddFace of face 2 of element 0 twice, and after
#     AddFacesFromNodeSet with the nodes of row 4;
#   8, cells, i, node indices of face i of that list, i = 0, 1;
#   6, cells, step, time, iterations, converged, T[36]: 8 EULER_IMPLICIT
#     steps of 20 s (10 iterations, abstolS 1e-6) of the model with k 45,
#     c 480, density 7800, every node at 300 K, the x low nodes fixed at
#     320 K, ChLoaderHeatFlux 1500 W/m^2 (2 points) on the x high faces and
#     ChLoaderHeatConvection 25 W/m^2/K at 280 K (2 points) on the z high
#     faces of the builder lists, in a ChLoadContainer.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/builder.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/multiphysics/ChBuilderVolume.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChLoaderHeatConvection.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChSurfaceOfModel.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

template <class B>
void run(int cells) {
    ChFramed frame(ChVector3d(0.1, -0.2, 0.3), QuatFromAngleAxis(0.4, ChVector3d(1, 2, 2).GetNormalized()));
    B builder;
    builder.BuildVolume(frame, 3, 2, 2, 0.6, 0.3, 0.2);
    std::map<ChNodeFEAbase*, int> index;
    auto& nodes = builder.nodes.list();
    for (size_t i = 0; i < nodes.size(); ++i) {
        index[nodes[i].get()] = (int)i;
        ChVector3d p = *nodes[i];
        std::cout << 1 << ',' << cells << ',' << i << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
    }
    std::vector<std::shared_ptr<ChFieldElement>> elements;
    if constexpr (std::is_same_v<B, ChBuilderVolumeBox>) {
        for (auto& e : builder.elements.list())
            elements.push_back(e);
    } else {
        for (auto& group : builder.elements.list())
            for (auto& e : group)
                elements.push_back(e);
    }
    for (size_t e = 0; e < elements.size(); ++e) {
        std::cout << 2 << ',' << cells << ',' << e;
        for (unsigned int i = 0; i < elements[e]->GetNumNodes(); ++i)
            std::cout << ',' << index.at(elements[e]->GetNode(i).get());
        std::cout << '\n';
    }
    auto face_row = [&](int kind, int side, const std::shared_ptr<ChFieldElementSurface>& f) {
        std::cout << kind << ',' << cells;
        if (side >= 0)
            std::cout << ',' << side;
        for (unsigned int i = 0; i < f->GetNumNodes(); ++i)
            std::cout << ',' << index.at(f->GetNode(i).get());
        std::cout << '\n';
    };
    std::vector<std::shared_ptr<ChFieldElementSurface>>* sides[6] = {&builder.faces_x_lo, &builder.faces_x_hi,
                                                                    &builder.faces_y_lo, &builder.faces_y_hi,
                                                                    &builder.faces_z_lo, &builder.faces_z_hi};
    for (int s = 0; s < 6; ++s)
        for (auto& f : *sides[s])
            face_row(3, s, f);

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

    std::vector<std::shared_ptr<ChNodeFEAbase>> far;
    for (int j = 0; j <= 2; ++j)
        for (int k = 0; k <= 2; ++k)
            far.push_back(builder.nodes.at(3, j, k));
    ChSurfaceOfModel by_nodes(model.get());
    by_nodes.AddFacesFromNodeSet(far);
    for (auto& f : by_nodes.GetFaces())
        face_row(4, -1, f);
    ChSurfaceOfModel boundary(model.get());
    boundary.AddFacesFromBoundary();
    for (auto& f : boundary.GetFaces())
        face_row(5, -1, f);
    ChSurfaceOfModel surface;
    bool none = surface.Getmodel() == nullptr;
    surface.Setmodel(model.get());
    std::cout << 7 << ',' << cells << ',' << none << ',' << (surface.Getmodel() == model.get());
    auto first = std::dynamic_pointer_cast<ChFieldElementVolume>(elements[0]);
    auto face = first->BuildFace(2, first);
    surface.AddFace(face);
    surface.AddFace(face);
    std::cout << ',' << surface.GetFaces().size();
    surface.AddFacesFromNodeSet(far);
    std::cout << ',' << surface.GetFaces().size() << '\n';
    for (int i = 0; i < 2; ++i)
        face_row(8, i, surface.GetFaces()[i]);

    for (auto& n : nodes)
        field->NodeData(n).T() = 300;
    for (int j = 0; j <= 2; ++j)
        for (int k = 0; k <= 2; ++k) {
            auto& d = field->NodeData(builder.nodes.at(0, j, k));
            d.T() = 320;
            d.SetFixed(true);
        }
    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    for (auto& f : builder.faces_x_hi) {
        auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(f, field);
        auto l = chrono_types::make_shared<ChLoaderHeatFlux>(surface);
        l->SetSurfaceHeatFlux(1500);
        l->SetIntegrationPoints(2);
        container->Add(chrono_types::make_shared<ChLoad>(l));
    }
    for (auto& f : builder.faces_z_hi) {
        auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(f, field);
        auto l = chrono_types::make_shared<ChLoaderHeatConvection>(surface, field);
        l->SetSurfaceConvectionCoeff(25);
        l->SetFluidTemperature(280);
        l->SetIntegrationPoints(2);
        container->Add(chrono_types::make_shared<ChLoad>(l));
    }
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
    auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
    stepper->SetMaxIters(10);
    stepper->SetAbsTolerances(1e-6);
    stepper->SetVerbose(true);
    auto print = [&](int step, int n, int converged) {
        std::cout << 6 << ',' << cells << ',' << step << ',' << sys.GetChTime() << ',' << n << ',' << converged;
        for (auto& node : nodes)
            std::cout << ',' << field->NodeData(node).T();
        std::cout << '\n';
    };
    sys.Setup();
    sys.Update();
    print(0, 0, 0);
    for (int s = 1; s <= 8; ++s) {
        std::ostringstream text;
        auto* old = std::cout.rdbuf(text.rdbuf());
        sys.DoStepDynamics(20);
        std::cout.rdbuf(old);
        std::istringstream lines(text.str());
        std::string line;
        while (std::getline(lines, line))
            if (line.find("Euler iteration") != std::string::npos)
                std::cerr << "cells " << cells << " step " << s << line << '\n';
        int n = stepper->GetNumStepIterations();
        print(s, n, n < 10 ? 1 : 0);
    }
}

int main() {
    std::cout << std::setprecision(17);
    std::cerr << std::setprecision(6);
    run<ChBuilderVolumeBox>(0);
    run<ChBuilderVolumeBoxTetra>(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/builder.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/builder"
"$out/builder" > "$out/cpp.csv"
