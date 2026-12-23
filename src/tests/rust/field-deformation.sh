#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-deformation.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits. One row per element, material,
# state and configuration of ChFEModelDeformation:
#   nodes (4 Tetrahedron4, 8 Hexahedron8), material, state, quadrature order
#   (0 for the default), K, R and M factors,
#   reference X[3n], positions x[3n], velocities v[3n],
#   ElementComputeInternalLoads Fi[3n],
#   ElementComputeKRMmatrices H[3n x 3n row-major].
# Configurations: default order with (1.3, 0.7, 2.1) and (0, 0, 1); for the
# materials without viscosity also (1, 0, 0) and order 3 with (1.3, 0.7, 2.1).
# R = 0 is skipped for viscous materials: the model then passes no damping
# tangent, which ChMaterial3DStressViscoNewton dereferences.
# Materials: 1 StVenant (E 2e5, nu 0.3, density 7800 set after construction),
# 2 Neo-Hookean (E 1e6, nu 0.45, density 1200), 3 parallel Neo-Hookean
# (E 1e6, nu 0.45) + ViscoNewton (150, 40), density 1000, 4 Ogden
# SetAsEquivalentNeoHookean (E 1e6, nu 0.3), density 1000.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/deformation.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressOgden.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"

using namespace chrono;
using namespace chrono::fea;

struct Probe : public ChFEModelDeformation {
    using ChFEModelDeformation::ChFEModelDeformation;
    using ChFEModelDeformation::ElementComputeInternalLoads;
    using ChFEModelDeformation::ElementComputeKRMmatrices;
    using ChFEModelDeformation::ElementData;
    using ChFEModelDeformation::InitialDataSetup;
};

std::shared_ptr<ChMaterial3DStress> Material(int kind) {
    if (kind == 1) {
        auto m = chrono_types::make_shared<ChMaterial3DStressStVenant>(2.0e5, 0.3);
        m->SetDensity(7800);
        return m;
    }
    if (kind == 4) {
        auto o = chrono_types::make_shared<ChMaterial3DStressOgden>();
        o->SetAsEquivalentNeoHookean(1.0e6, 0.3);
        return o;
    }
    auto neo = chrono_types::make_shared<ChMaterial3DStressNeoHookean>(1.0e6, 0.45);
    if (kind == 2) {
        neo->SetDensity(1200);
        return neo;
    }
    auto visco = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
    visco->SetVolumetricDamping(150);
    visco->SetDeviatoricDamping(40);
    auto p = chrono_types::make_shared<ChMaterial3DStressParallel>();
    p->SetMaterialA(neo);
    p->SetMaterialB(visco);
    return p;
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<std::vector<ChVector3d>> references{
        {{1.1, 0.05, -0.1}, {0.1, 0.95, 0.05}, {-0.05, 0.1, 1.2}, {0.02, -0.03, 0.01}},
        {{0, 0, 0}, {1.1, 0.05, 0}, {1.05, 0.9, -0.05}, {-0.1, 1.0, 0.02},
         {0.05, -0.02, 1.0}, {1.0, 0.1, 1.1}, {1.1, 1.05, 0.95}, {0.0, 0.95, 1.05}},
    };
    for (const auto& X : references) {
        const int n = (int)X.size();
        for (int kind = 1; kind <= 4; ++kind) {
          struct Config { int order; double k, r, m; };
          std::vector<Config> configs{{0, 1.3, 0.7, 2.1}, {0, 0, 0, 1}};
          if (kind != 3)
              configs.insert(configs.end(), {{0, 1, 0, 0}, {3, 1.3, 0.7, 2.1}});
          for (const auto& config : configs) {
            for (int state = 0; state < 2; ++state) {
                auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
                auto model = chrono_types::make_shared<Probe>(field);
                model->material = Material(kind);
                std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
                for (const auto& p : X) {
                    nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(p));
                    field->AddNode(nodes.back());
                }
                std::shared_ptr<ChFieldElement> element;
                if (n == 4) {
                    auto e = chrono_types::make_shared<ChFieldElementTetrahedron4>();
                    e->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
                    element = e;
                } else {
                    auto e = chrono_types::make_shared<ChFieldElementHexahedron8>();
                    e->SetNodes({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]});
                    element = e;
                }
                if (config.order)
                    element->SetQuadratureOrder(config.order);
                model->AddElement(element);
                model->InitialDataSetup();
                const ChMatrix33d R(QuatFromAngleAxis(state ? 2.4 : 0.3, ChVector3d(1, -2, 3).GetNormalized()));
                std::vector<ChVector3d> x, v;
                for (int i = 0; i < n; ++i) {
                    ChVector3d s(X[i].x() * (state ? 0.85 : 1.08), X[i].y() * (state ? 1.1 : 0.97), X[i].z());
                    ChVector3d d(0.03 * std::sin(7.0 * i + state), -0.02 * std::cos(5.0 * i), 0.025 * std::sin(3.0 * i + 1));
                    x.push_back(R * s + d + ChVector3d(0.4, -0.2, 0.1));
                    v.push_back(ChVector3d(0.4 * std::cos(3.0 * i), -0.3 * std::sin(2.0 * i + state), 0.2 * std::cos(i + 0.5)));
                    field->NodeData(nodes[i]).SetPos(x.back());
                    field->NodeData(nodes[i]).SetPosDt(v.back());
                }
                auto& data = model->ElementData(element);
                ChVectorDynamic<> Fi;
                model->ElementComputeInternalLoads(element, data, Fi);
                ChMatrixDynamic<> H(3 * n, 3 * n);
                model->ElementComputeKRMmatrices(element, data, H, config.k, config.r, config.m);
                std::cout << n << ',' << kind << ',' << state << ',' << config.order << ',' << config.k << ','
                          << config.r << ',' << config.m;
                const std::vector<ChVector3d>* lists[] = {&X, &x, &v};
                for (const auto* list : lists)
                    for (const auto& p : *list)
                        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                for (int i = 0; i < 3 * n; ++i)
                    std::cout << ',' << Fi(i);
                for (int i = 0; i < 3 * n; ++i)
                    for (int j = 0; j < 3 * n; ++j)
                        std::cout << ',' << H(i, j);
                std::cout << '\n';
            }
          }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/deformation.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/deformation"
"$out/deformation" > "$out/cpp.csv"
