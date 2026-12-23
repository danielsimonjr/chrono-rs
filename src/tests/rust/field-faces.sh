#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-faces.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. Heat loaders on the faces and
# the volume of a ChFieldElementHexahedron8, and on the faces of a
# ChFEModelThermal mesh. Rows by kind:
#   1, face, loader, order, a, b, Q[4] (ChLoaderUVdistributed::ComputeQ on a
#     ChFieldElementLoadableSurface of a ChFieldHexahedron8Face of the
#     distorted hexahedron below, nodal temperatures below), then at
#     (u, v) = (0.3, -0.2): N[4], ComputeJ, ComputeNormal[3] and the face
#     node indices[4]. Loader 1 ChLoaderHeatFlux (a), 2
#     ChLoaderHeatConvection (h a, fluid b), 3 ChLoaderHeatRadiation
#     (emissivity a, environment b); orders 1 to 3.
#   2, order, q, Q[8] (ChLoaderHeatVolumetricSource on a
#     ChFieldElementLoadableVolume of the hexahedron), orders 1 to 3.
#   3, step, time, iterations, converged, T[13], Q[13]: ChFEModelThermal
#     with ChMaterial3DThermalLinear (k 45, c 480, density 7800) on the mesh
#     of field-model.sh (tetrahedron of order 2), all nodes at 300 K, the
#     four nodes at x = 0 fixed at 320 K, and a ChLoadContainer with flux
#     2000 W/m2 on face 4 of hexahedron 0 (order 2), convection h 30, fluid
#     250 K on face 3 of hexahedron 1 (order 2), radiation emissivity 0.8,
#     environment 500 K on face 3 of the tetrahedron (order 3), flux
#     -400 W/m2 on face 1 of the tetrahedron (order 1) and a volumetric
#     source of 5e4 W/m3 in hexahedron 1 (order 2); 15 steps of 20 s of
#     ChTimestepperEulerImplicit with 10 iterations and abstolS 1e-6.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/faces.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8Face.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableVolume.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChLoaderHeatConvection.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"
#include "chrono/fea/multiphysics/ChLoaderHeatRadiation.h"
#include "chrono/fea/multiphysics/ChLoaderHeatVolumetricSource.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"

using namespace chrono;
using namespace chrono::fea;

std::shared_ptr<ChLoaderUVdistributed> Loader(int kind, double a, double b, int order,
                                              std::shared_ptr<ChFieldElementLoadableSurface> surface,
                                              std::shared_ptr<ChFieldTemperature> field) {
    if (kind == 1) {
        auto l = chrono_types::make_shared<ChLoaderHeatFlux>(surface);
        l->SetSurfaceHeatFlux(a);
        l->SetIntegrationPoints(order);
        return l;
    } else if (kind == 2) {
        auto l = chrono_types::make_shared<ChLoaderHeatConvection>(surface, field);
        l->SetSurfaceConvectionCoeff(a);
        l->SetFluidTemperature(b);
        l->SetIntegrationPoints(order);
        return l;
    }
    auto l = chrono_types::make_shared<ChLoaderHeatRadiation>(surface, field);
    l->SetSurfaceEmissivity(a);
    l->SetEnvironmentTemperature(b);
    l->SetIntegrationPoints(order);
    return l;
}

int main() {
    std::cout << std::setprecision(17);
    {
        std::vector<ChVector3d> x{{0, 0, 0},       {1.2, 0.1, -0.05}, {1.3, 0.9, 0.1}, {-0.1, 1.1, 0.05},
                                  {0.05, -0.1, 0.8}, {1.1, 0.05, 1.0}, {1.25, 1.0, 0.95}, {0.1, 0.95, 1.1}};
        std::vector<double> temps{300, 420, 350, 280, 390, 310, 460, 330};
        auto field = chrono_types::make_shared<ChFieldTemperature>();
        std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> n;
        for (int i = 0; i < 8; ++i) {
            n.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(x[i]));
            field->AddNode(n[i]);
            field->NodeData(n[i]).T() = temps[i];
        }
        auto hex = chrono_types::make_shared<ChFieldElementHexahedron8>();
        hex->SetNodes({n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]});
        struct Load {
            int kind;
            double a, b;
        };
        std::vector<Load> loads{{1, 1500, 0}, {2, 25, 310}, {3, 0.8, 290}, {3, 0.35, 500}};
        for (int face = 0; face < 6; ++face) {
            auto element = hex->BuildFace(face, hex);
            auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(element, field);
            for (int order : {1, 2, 3}) {
                for (const auto& load : loads) {
                    auto loader = Loader(load.kind, load.a, load.b, order, surface, field);
                    loader->ComputeQ(nullptr, nullptr);
                    std::cout << 1 << ',' << face << ',' << load.kind << ',' << order << ',' << load.a << ',' << load.b;
                    for (int i = 0; i < 4; ++i)
                        std::cout << ',' << loader->Q(i);
                    ChRowVectorDynamic<> N(4);
                    element->ComputeN(ChVector3d(0.3, -0.2, 0), N);
                    for (int i = 0; i < 4; ++i)
                        std::cout << ',' << N(i);
                    ChMatrix33d J;
                    std::cout << ',' << element->ComputeJ(ChVector3d(0.3, -0.2, 0), J);
                    ChVector3d normal = element->ComputeNormal(0.3, -0.2);
                    std::cout << ',' << normal.x() << ',' << normal.y() << ',' << normal.z();
                    for (int i = 0; i < 4; ++i) {
                        auto node = element->GetNode(i);
                        int k = 0;
                        while (n[k] != node)
                            ++k;
                        std::cout << ',' << k;
                    }
                    std::cout << '\n';
                }
            }
        }
        auto volume = chrono_types::make_shared<ChFieldElementLoadableVolume>(hex, field);
        for (int order : {1, 2, 3}) {
            ChLoaderHeatVolumetricSource source(volume);
            source.SetVolumeHeatFlux(2.0e4);
            source.SetIntegrationPoints(order);
            source.ComputeQ(nullptr, nullptr);
            std::cout << 2 << ',' << order << ',' << 2.0e4;
            for (int i = 0; i < 8; ++i)
                std::cout << ',' << source.Q(i);
            std::cout << '\n';
        }
    }
    {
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
        std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 2; ++j)
                for (int k = 0; k < 2; ++k)
                    nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(
                        ChVector3d(0.5 * i + 0.02 * j * k, 0.3 * j + 0.01 * i * k, 0.25 * k - 0.015 * i * j)));
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(1.25, 0.15, 0.12)));
        for (auto& n : nodes) {
            field->AddNode(n);
            field->NodeData(n).T() = 300;
        }
        auto id = [](int i, int j, int k) { return 4 * i + 2 * j + k; };
        std::vector<std::shared_ptr<ChFieldElementHexahedron8>> hexes;
        for (int i = 0; i < 2; ++i) {
            auto h = chrono_types::make_shared<ChFieldElementHexahedron8>();
            h->SetNodes({nodes[id(i, 0, 0)], nodes[id(i + 1, 0, 0)], nodes[id(i + 1, 1, 0)], nodes[id(i, 1, 0)],
                         nodes[id(i, 0, 1)], nodes[id(i + 1, 0, 1)], nodes[id(i + 1, 1, 1)], nodes[id(i, 1, 1)]});
            model->AddElement(h);
            hexes.push_back(h);
        }
        auto t = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        t->SetNodes(nodes[id(2, 1, 0)], nodes[id(2, 0, 0)], nodes[id(2, 0, 1)], nodes[12]);
        t->SetQuadratureOrder(2);
        model->AddElement(t);
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k) {
                auto& d = field->NodeData(nodes[id(0, j, k)]);
                d.T() = 320;
                d.SetFixed(true);
            }
        auto container = chrono_types::make_shared<ChLoadContainer>();
        sys.Add(container);
        auto face_load = [&](std::shared_ptr<ChFieldElementVolume> e, int face, int kind, double a, double b,
                             int order) {
            auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(e->BuildFace(face, e), field);
            container->Add(chrono_types::make_shared<ChLoad>(Loader(kind, a, b, order, surface, field)));
        };
        face_load(hexes[0], 4, 1, 2000, 0, 2);
        face_load(hexes[1], 3, 2, 30, 250, 2);
        face_load(t, 3, 3, 0.8, 500, 3);
        face_load(t, 1, 1, -400, 0, 1);
        auto volume = chrono_types::make_shared<ChFieldElementLoadableVolume>(hexes[1], field);
        auto source = chrono_types::make_shared<ChLoaderHeatVolumetricSource>(volume);
        source->SetVolumeHeatFlux(5e4);
        source->SetIntegrationPoints(2);
        container->Add(chrono_types::make_shared<ChLoad>(source));
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT);
        auto stepper = std::dynamic_pointer_cast<ChTimestepperImplicit>(sys.GetTimestepper());
        stepper->SetMaxIters(10);
        stepper->SetAbsTolerances(1e-6);
        stepper->SetVerbose(true);
        auto print = [&](int step, int n, int converged) {
            ChVectorDynamic<> R(sys.GetNumCoordsVelLevel());
            R.setZero();
            sys.LoadResidual_F(R, 1.0);
            std::cout << 3 << ',' << step << ',' << sys.GetChTime() << ',' << n << ',' << converged;
            for (auto& n : nodes)
                std::cout << ',' << field->NodeData(n).T();
            for (auto& n : nodes) {
                auto& d = field->NodeData(n);
                std::cout << ',' << (d.IsFixed() ? 0.0 : R(d.DataGetOffsetVelLevel()));
            }
            std::cout << '\n';
        };
        sys.Setup();
        sys.Update();
        print(0, 0, 0);
        for (int s = 1; s <= 15; ++s) {
            std::ostringstream text;
            auto* old = std::cout.rdbuf(text.rdbuf());
            sys.DoStepDynamics(20);
            std::cout.rdbuf(old);
            std::istringstream lines(text.str());
            std::string line;
            while (std::getline(lines, line))
                if (line.find("Euler iteration") != std::string::npos)
                    std::cerr << "step " << s << line << '\n';
            int n = stepper->GetNumStepIterations();
            print(s, n, n < 10 ? 1 : 0);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/faces.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/faces"
"$out/faces" > "$out/cpp.csv"
