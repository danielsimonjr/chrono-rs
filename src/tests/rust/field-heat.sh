#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-heat.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits, three row kinds:
#  0, material, T, grad T[3], q[3], tangent[9 row-major], Z (the dT/dt multiplier)
#     material 1: ChMaterial3DThermalLinear k = 2.5, c = 900, rho = 2700
#     material 2: ChMaterial3DThermalNonlinear, k(T) and c(T) from the
#                 ChFunctionInterp knots below, rho = 7800
#     material 3: ChMaterial3DThermalLinear with default values
#  1, continuum, density, matrix[9], Z, scalar
#     continuum 1: ChContinuumPoisson3D (scalar 0)
#     continuum 2: ChContinuumThermal k = 3.5, c = 450, rho = 7850 (scalar k)
#     continuum 3: ChContinuumElectrostatics relative permittivity 4.5 (scalar e)
#  2, loader, face, order, p0, p1, nodes[12], T[4], Q[3], normal[3]
#     loader 1 ChLoaderHeatFlux (q), 2 ChLoaderHeatConvection (h, T fluid),
#     3 ChLoaderHeatRadiation (emissivity, T environment), on the
#     ChFieldElementLoadableSurface of a ChFieldTetrahedron4Face.
#  3, order, q, nodes[12], Q[4] (ChLoaderHeatVolumetricSource on ChFieldElementLoadableVolume)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/heat.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChContinuumElectrostatics.h"
#include "chrono/fea/ChContinuumThermal.h"
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableVolume.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChLoaderHeatConvection.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"
#include "chrono/fea/multiphysics/ChLoaderHeatRadiation.h"
#include "chrono/fea/multiphysics/ChLoaderHeatVolumetricSource.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalNonlinear.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/functions/ChFunctionInterp.h"

using namespace chrono;
using namespace chrono::fea;

void Put(const ChMatrixDynamic<>& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << m(i, j);
}

void Material(int id, ChMaterial3DThermal& m, double T, ChVector3d g) {
    ChVector3d q;
    ChMatrix33d t;
    double z;
    m.ComputeHeatFlux(q, g, T, nullptr, nullptr);
    m.ComputeTangentModulus(t, g, T, nullptr, nullptr);
    m.ComputeDtMultiplier(z, T, nullptr, nullptr);
    std::cout << 0 << ',' << id << ',' << T << ',' << g.x() << ',' << g.y() << ',' << g.z() << ',' << q.x() << ','
              << q.y() << ',' << q.z();
    Put(t);
    std::cout << ',' << z << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChMaterial3DThermalLinear linear;
    linear.SetThermalConductivity(2.5);
    linear.SetSpecificHeatCapacity(900);
    linear.SetDensity(2700);
    ChMaterial3DThermalNonlinear nonlinear;
    auto k = chrono_types::make_shared<ChFunctionInterp>();
    for (auto [x, y] : std::vector<std::pair<double, double>>{{0, 1.5}, {100, 2.5}, {300, 2.0}})
        k->AddPoint(x, y);
    auto c = chrono_types::make_shared<ChFunctionInterp>();
    for (auto [x, y] : std::vector<std::pair<double, double>>{{0, 800}, {200, 1000}, {400, 950}})
        c->AddPoint(x, y);
    nonlinear.SetThermalConductivity(k);
    nonlinear.SetSpecificHeatCapacity(c);
    nonlinear.SetDensity(7800);
    ChMaterial3DThermalLinear defaults;
    for (double T : {-50.0, 0.0, 50.0, 100.0, 250.0, 300.0, 450.0}) {
        for (ChVector3d g : {ChVector3d(0, 0, 0), ChVector3d(12.5, -3, 0.25), ChVector3d(-40, 7, -16)}) {
            Material(1, linear, T, g);
            Material(2, nonlinear, T, g);
            Material(3, defaults, T, g);
        }
    }
    ChContinuumPoisson3D poisson;
    poisson.SetDensity(1500);
    ChContinuumThermal thermal;
    thermal.SetThermalConductivity(3.5);
    thermal.SetSpecificHeatCapacity(450);
    thermal.SetDensity(7850);
    ChContinuumElectrostatics electro;
    electro.SetRelativePermettivity(4.5);
    std::cout << 1 << ',' << 1 << ',' << poisson.GetDensity();
    Put(poisson.GetConstitutiveMatrix());
    std::cout << ',' << poisson.Get_DtMultiplier() << ',' << 0 << '\n';
    std::cout << 1 << ',' << 2 << ',' << thermal.GetDensity();
    Put(thermal.GetConductivityMatrix());
    std::cout << ',' << thermal.Get_DtMultiplier() << ',' << thermal.GetThermalConductivity() << '\n';
    std::cout << 1 << ',' << 3 << ',' << electro.GetDensity();
    Put(electro.GetPermittivityMatrix());
    std::cout << ',' << electro.Get_DtMultiplier() << ',' << electro.GetPermittivity() << '\n';

    std::vector<std::array<ChVector3d, 4>> tets{
        {ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1), ChVector3d(0, 0, 0)},
        {ChVector3d(0.2, -0.1, 0.4), ChVector3d(1.4, 0.3, 0.1), ChVector3d(0.5, 1.6, -0.2), ChVector3d(0.7, 0.4, 1.3)},
    };
    std::array<double, 4> temps{300, 420, 350, 280};
    struct Load { int kind; double a, b; };
    std::vector<Load> loads{{1, 1500, 0}, {1, -250, 0}, {2, 25, 310}, {2, 8, 450}, {3, 0.8, 290}, {3, 0.35, 500}};
    for (const auto& x : tets) {
        std::array<std::shared_ptr<ChNodeFEAfieldXYZ>, 4> n;
        auto field = chrono_types::make_shared<ChFieldTemperature>();
        for (int i = 0; i < 4; ++i) {
            n[i] = chrono_types::make_shared<ChNodeFEAfieldXYZ>(x[i]);
            field->AddNode(n[i]);
            field->NodeData(n[i]).T() = temps[i];
        }
        auto element = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        element->SetNodes(n[0], n[1], n[2], n[3]);
        for (int face = 0; face < 4; ++face) {
            auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(element->BuildFace(face, element), field);
            for (int order : {1, 2, 3}) {
                for (const auto& load : loads) {
                    std::shared_ptr<ChLoaderUVdistributed> loader;
                    if (load.kind == 1) {
                        auto l = chrono_types::make_shared<ChLoaderHeatFlux>(surface);
                        l->SetSurfaceHeatFlux(load.a);
                        l->SetIntegrationPoints(order);
                        loader = l;
                    } else if (load.kind == 2) {
                        auto l = chrono_types::make_shared<ChLoaderHeatConvection>(surface, field);
                        l->SetSurfaceConvectionCoeff(load.a);
                        l->SetFluidTemperature(load.b);
                        l->SetIntegrationPoints(order);
                        loader = l;
                    } else {
                        auto l = chrono_types::make_shared<ChLoaderHeatRadiation>(surface, field);
                        l->SetSurfaceEmissivity(load.a);
                        l->SetEnvironmentTemperature(load.b);
                        l->SetIntegrationPoints(order);
                        loader = l;
                    }
                    loader->ComputeQ(nullptr, nullptr);
                    std::cout << 2 << ',' << load.kind << ',' << face << ',' << order << ',' << load.a << ',' << load.b;
                    for (const auto& p : x)
                        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                    for (double t : temps)
                        std::cout << ',' << t;
                    for (int i = 0; i < 3; ++i)
                        std::cout << ',' << loader->Q(i);
                    ChVector3d normal = surface->ComputeNormal(0.25, 0.25);
                    std::cout << ',' << normal.x() << ',' << normal.y() << ',' << normal.z() << '\n';
                }
            }
        }
        auto volume = chrono_types::make_shared<ChFieldElementLoadableVolume>(element, field);
        for (int order : {1, 2, 3}) {
            ChLoaderHeatVolumetricSource source(volume);
            source.SetVolumeHeatFlux(2.0e4);
            source.SetIntegrationPoints(order);
            source.ComputeQ(nullptr, nullptr);
            std::cout << 3 << ',' << order << ',' << 2.0e4;
            for (const auto& p : x)
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
            for (int i = 0; i < 4; ++i)
                std::cout << ',' << source.Q(i);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/heat.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/heat"
"$out/heat" > "$out/cpp.csv"
