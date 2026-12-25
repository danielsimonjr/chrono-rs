#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-properties.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the getters of the materials and
# heat loaders of chrono/fea/multiphysics after their constructors and setters.
#  0, case, then per material in preorder (a parallel material, then A, then B):
#     kind (1 StVenant, 2 NeoHookean, 4 ViscoLinear, 5 ViscoNewton, 6 Parallel),
#     GetYoungModulus, GetPoissonRatio, GetShearModulus, GetDensity,
#     GetRayleighDampingAlpha, GetRayleighDampingBeta, GetVolumetricDamping,
#     GetDeviatoricDamping (nan where the class has no such getter)
#  1, case, T, GetThermalConductivity at T, GetSpecificHeatCapacity at T, GetDensity
#     (ChMaterial3DThermalLinear and ChMaterial3DThermalNonlinear)
#  2, case, loader (1 flux, 2 convection, 3 radiation, 4 volumetric source),
#     defaults (1 as constructed, 0 after the setters), set values a, b,
#     GetSurfaceHeatFlux, GetSurfaceConvectionCoeff, GetFluidTemperature,
#     GetSurfaceEmissivity, GetEnvironmentTemperature, GetVolumeHeatFlux
#  3, case, set expansion, set rest temperature, set density (kNaN: not set),
#     GetThermalExpansionCoefficient, GetRestTemperature, GetDensity, the
#     densities of material_stress and material_thermal and
#     IsSpatialVelocityGradientNeeded (ChMaterial3DThermalStress)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/properties.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/fea/multiphysics/ChField.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableVolume.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChLoaderHeatConvection.h"
#include "chrono/fea/multiphysics/ChLoaderHeatFlux.h"
#include "chrono/fea/multiphysics/ChLoaderHeatRadiation.h"
#include "chrono/fea/multiphysics/ChLoaderHeatVolumetricSource.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressNeoHookean.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressParallel.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressViscoNewton.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalNonlinear.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalStress.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/functions/ChFunctionInterp.h"

using namespace chrono;
using namespace chrono::fea;

const double kNaN = std::nan("");

void Elastic(int kind, double E, double nu, double G, double rho, double a, double b) {
    std::cout << ',' << kind << ',' << E << ',' << nu << ',' << G << ',' << rho << ',' << a << ',' << b << ','
              << kNaN << ',' << kNaN;
}

void Put(ChMaterial3DStress& m) {
    if (auto s = dynamic_cast<ChMaterial3DStressStVenant*>(&m))
        Elastic(1, s->GetYoungModulus(), s->GetPoissonRatio(), s->GetShearModulus(), s->GetDensity(),
                s->GetRayleighDampingAlpha(), s->GetRayleighDampingBeta());
    else if (auto s = dynamic_cast<ChMaterial3DStressNeoHookean*>(&m))
        Elastic(2, s->GetYoungModulus(), s->GetPoissonRatio(), s->GetShearModulus(), s->GetDensity(),
                s->GetRayleighDampingAlpha(), s->GetRayleighDampingBeta());
    else if (auto s = dynamic_cast<ChMaterial3DStressViscoLinear*>(&m))
        std::cout << ',' << 4 << ',' << kNaN << ',' << kNaN << ',' << kNaN << ',' << s->GetDensity() << ',' << kNaN << ','
                  << kNaN << ',' << s->GetVolumetricDamping() << ',' << s->GetDeviatoricDamping();
    else if (auto s = dynamic_cast<ChMaterial3DStressViscoNewton*>(&m))
        std::cout << ',' << 5 << ',' << kNaN << ',' << kNaN << ',' << kNaN << ',' << s->GetDensity() << ',' << kNaN << ','
                  << kNaN << ',' << s->GetVolumetricDamping() << ',' << s->GetDeviatoricDamping();
    else if (auto s = dynamic_cast<ChMaterial3DStressParallel*>(&m)) {
        std::cout << ',' << 6 << ',' << kNaN << ',' << kNaN << ',' << kNaN << ',' << s->GetDensity() << ',' << kNaN << ','
                  << kNaN << ',' << kNaN << ',' << kNaN;
        Put(*s->GetMaterialA());
        Put(*s->GetMaterialB());
    }
}

void Stress(int id, ChMaterial3DStress& m) {
    std::cout << 0 << ',' << id;
    Put(m);
    std::cout << '\n';
}

void Thermal(int id, ChMaterial3DThermalLinear& m, double T) {
    std::cout << 1 << ',' << id << ',' << T << ',' << m.GetThermalConductivity() << ','
              << m.GetSpecificHeatCapacity() << ',' << m.GetDensity() << '\n';
}

void Thermal(int id, ChMaterial3DThermalNonlinear& m, double T) {
    std::cout << 1 << ',' << id << ',' << T << ',' << m.GetThermalConductivity()->GetVal(T) << ','
              << m.GetSpecificHeatCapacity()->GetVal(T) << ',' << m.GetDensity() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    // Stress materials.
    ChMaterial3DStressStVenant stvenant;
    Stress(1, stvenant);
    ChMaterial3DStressStVenant steel(2.1e11, 0.3, 7800);
    Stress(2, steel);
    steel.SetRayleighDampingAlpha(0.5);
    steel.SetRayleighDampingBeta(1e-3);
    steel.SetDensity(7800);
    Stress(3, steel);
    steel.SetShearModulus(7.5e10);
    Stress(4, steel);
    ChMaterial3DStressNeoHookean neo;
    Stress(5, neo);
    ChMaterial3DStressNeoHookean rubber(5e6, 0.45, 1200);
    rubber.SetRayleighDampingAlpha(-2);
    rubber.SetRayleighDampingBeta(3e-4);
    rubber.SetDensity(1100);
    rubber.SetYoungModulus(6e6);
    Stress(6, rubber);
    ChMaterial3DStressViscoLinear linear;
    Stress(7, linear);
    linear.SetDeviatoricDamping(3);
    linear.SetVolumetricDamping(-7);
    Stress(8, linear);
    ChMaterial3DStressViscoNewton newton;
    newton.SetDeviatoricDamping(0.5);
    newton.SetVolumetricDamping(1.5);
    newton.SetDensity(900);
    Stress(9, newton);
    auto a = chrono_types::make_shared<ChMaterial3DStressStVenant>(1e6, 0.25);
    a->SetRayleighDampingBeta(0.02);
    auto b = chrono_types::make_shared<ChMaterial3DStressViscoLinear>();
    b->SetVolumetricDamping(2);
    b->SetDeviatoricDamping(4);
    ChMaterial3DStressParallel parallel;
    parallel.SetMaterialA(a);
    parallel.SetMaterialB(b);
    Stress(10, parallel);
    parallel.SetDensity(1500);
    Stress(11, parallel);

    // Thermal materials.
    ChMaterial3DThermalLinear tlin;
    Thermal(1, tlin, 300);
    tlin.SetThermalConductivity(2.5);
    tlin.SetSpecificHeatCapacity(900);
    tlin.SetDensity(2700);
    Thermal(2, tlin, 300);
    ChMaterial3DThermalNonlinear tnon;
    Thermal(3, tnon, 300);
    auto k = chrono_types::make_shared<ChFunctionInterp>();
    for (auto [x, y] : {std::pair<double, double>{0, 1.5}, {100, 2.5}, {300, 2.0}})
        k->AddPoint(x, y);
    auto c = chrono_types::make_shared<ChFunctionInterp>();
    for (auto [x, y] : {std::pair<double, double>{0, 400}, {200, 500}, {400, 700}})
        c->AddPoint(x, y);
    tnon.SetThermalConductivity(k);
    tnon.SetSpecificHeatCapacity(c);
    tnon.SetDensity(7800);
    for (double T : {-50.0, 0.0, 50.0, 100.0, 250.0, 300.0, 350.0, 450.0})
        Thermal(4, tnon, T);
    tnon.SetThermalConductivity(4.5);
    tnon.SetSpecificHeatCapacity(450);
    Thermal(5, tnon, 120);

    // Heat loaders on a tetrahedron face and volume.
    std::array<std::shared_ptr<ChNodeFEAfieldXYZ>, 4> nodes;
    std::array<ChVector3d, 4> x = {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)};
    for (int i = 0; i < 4; ++i)
        nodes[i] = chrono_types::make_shared<ChNodeFEAfieldXYZ>(x[i]);
    auto element = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    element->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    auto field = chrono_types::make_shared<ChFieldTemperature>();
    for (auto& n : nodes)
        field->AddNode(n);
    auto face = chrono_types::make_shared<ChFieldTetrahedron4Face>(element, 0);
    auto surface = chrono_types::make_shared<ChFieldElementLoadableSurface>(face, field);
    auto volume = chrono_types::make_shared<ChFieldElementLoadableVolume>(element, field);
    auto row = [](int id, int loader, int defaults, double p, double q, double f, double h, double tf, double e,
                  double te, double s) {
        std::cout << 2 << ',' << id << ',' << loader << ',' << defaults << ',' << p << ',' << q << ',' << f << ','
                  << h << ',' << tf << ',' << e << ',' << te << ',' << s << '\n';
    };
    {
        ChLoaderHeatFlux l(surface);
        row(1, 1, 1, kNaN, kNaN, l.GetSurfaceHeatFlux(), kNaN, kNaN, kNaN, kNaN, kNaN);
        l.SetSurfaceHeatFlux(-250);
        row(2, 1, 0, -250, kNaN, l.GetSurfaceHeatFlux(), kNaN, kNaN, kNaN, kNaN, kNaN);
    }
    {
        ChLoaderHeatConvection l(surface, field);
        row(3, 2, 1, kNaN, kNaN, kNaN, l.GetSurfaceConvectionCoeff(), l.GetFluidTemperature(), kNaN, kNaN, kNaN);
        l.SetSurfaceConvectionCoeff(25);
        l.SetFluidTemperature(300);
        row(4, 2, 0, 25, 300, kNaN, l.GetSurfaceConvectionCoeff(), l.GetFluidTemperature(), kNaN, kNaN, kNaN);
    }
    {
        ChLoaderHeatRadiation l(surface, field);
        row(5, 3, 1, kNaN, kNaN, kNaN, kNaN, kNaN, l.GetSurfaceEmissivity(), l.GetEnvironmentTemperature(), kNaN);
        l.SetSurfaceEmissivity(0.8);
        l.SetEnvironmentTemperature(290);
        row(6, 3, 0, 0.8, 290, kNaN, kNaN, kNaN, l.GetSurfaceEmissivity(), l.GetEnvironmentTemperature(), kNaN);
    }
    {
        ChLoaderHeatVolumetricSource l(volume);
        row(7, 4, 1, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, l.GetVolumeHeatFlux());
        l.SetVolumeHeatFlux(2e4);
        row(8, 4, 0, 2e4, kNaN, kNaN, kNaN, kNaN, kNaN, kNaN, l.GetVolumeHeatFlux());
    }

    // ChMaterial3DThermalStress with a St Venant or a viscous stress part.
    auto thermo = [](int id, std::shared_ptr<ChMaterial3DStress> s, double e, double r, double rho) {
        ChMaterial3DThermalStress m;
        m.material_stress = s;
        m.material_thermal = chrono_types::make_shared<ChMaterial3DThermalLinear>();
        if (!std::isnan(e))
            m.SetThermalExpansionCoefficient(e);
        if (!std::isnan(r))
            m.SetRestTemperature(r);
        if (!std::isnan(rho))
            m.SetDensity(rho);
        std::cout << 3 << ',' << id << ',' << e << ',' << r << ',' << rho << ',' << m.GetThermalExpansionCoefficient()
                  << ',' << m.GetRestTemperature() << ',' << m.GetDensity() << ',' << m.material_stress->GetDensity()
                  << ',' << m.material_thermal->GetDensity() << ',' << m.IsSpatialVelocityGradientNeeded() << '\n';
    };
    thermo(1, chrono_types::make_shared<ChMaterial3DStressStVenant>(), kNaN, kNaN, kNaN);
    thermo(2, chrono_types::make_shared<ChMaterial3DStressStVenant>(7e10, 0.33), 2.3e-5, 293.15, 2700);
    auto visc = chrono_types::make_shared<ChMaterial3DStressViscoNewton>();
    thermo(3, visc, -1e-6, 0, 950);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/properties.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/properties"
"$out/properties" > "$out/cpp.csv"
