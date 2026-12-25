#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-extractors.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the material-point extractors
# of the field models of chrono/fea/multiphysics, read through
# get_data_per_matpoint_aux after IntLoadResidual_F has stored the
# auxiliary data. Nodes as in field-models.sh: 0 to 3 at the origin and
# the unit points of y, x and z, 4 to 11 the cube [1, 2]³; elements 0 =
# tetrahedron (0, 1, 2, 3), 1 = hexahedron (4, ..., 11). Node k with
# reference (x, y, z) sits at (x + 0.05 y + 0.01 k, y + 0.03 z x,
# z − 0.04 x + 0.002 k²) at temperature 300 + 10 k + 5 x y. Default
# materials; the thermo-deformation material takes the expansion 1e-4 and
# the rest temperature 300.
#  0, element, point, ChFEModelDeformation extractors: F, C, B, E, e, S
#     (second Piola-Kirchhoff) and σ (Cauchy), 9 values each, row-major
#  1, element, point, ChFEModelThermal ExtractHeatFlux (3)
#  2, element, point, ChFEModelThermoDeformation extractors: F, C, B, E, e,
#     S and σ (nan when the extractor returns nothing), then ExtractHeatFlux
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/extract.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"

using namespace chrono;
using namespace chrono::fea;
using Node = std::shared_ptr<ChNodeFEAfieldXYZ>;

std::vector<Node> nodes;
std::vector<ChVector3d> at = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {1, 1, 1}, {2, 1, 1},
                              {2, 2, 1}, {1, 2, 1}, {1, 1, 2}, {2, 1, 2}, {2, 2, 2}, {1, 2, 2}};

void PutM(const std::optional<ChMatrix33d>& m) {
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            std::cout << ',' << (m ? (*m)(i, j) : std::nan(""));
}
void PutV(const std::optional<ChVector3d>& v) {
    for (int i = 0; i < 3; ++i)
        std::cout << ',' << (v ? (*v)[i] : std::nan(""));
}

void Fill(ChFieldBase& field) {
    for (int k = 0; k < 12; ++k) {
        field.AddNode(nodes[k]);
        auto d = field.GetNodeDataPointer(nodes[k]);
        ChVector3d r = at[k];
        if (auto t = dynamic_cast<ChFieldDataTemperature*>(d))
            t->T() = 300 + 10 * k + 5 * r.x() * r.y();
        else if (auto p = dynamic_cast<ChFieldDataPos3D*>(d))
            p->SetPos(ChVector3d(r.x() + 0.05 * r.y() + 0.01 * k, r.y() + 0.03 * r.z() * r.x(),
                                 r.z() - 0.04 * r.x() + 0.002 * k * k));
    }
}

template <class M>
std::vector<std::shared_ptr<ChFieldElement>> Elements(M& m) {
    auto a = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    a->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    auto c = chrono_types::make_shared<ChFieldElementHexahedron8>();
    c->SetNodes({nodes[4], nodes[5], nodes[6], nodes[7], nodes[8], nodes[9], nodes[10], nodes[11]});
    m.AddElement(a);
    m.AddElement(c);
    m.SetupInitial();
    ChVectorDynamic<> R(64);
    R.setZero();
    m.IntLoadResidual_F(0, R, 1.0);
    return {a, c};
}

int main() {
    std::cout << std::setprecision(17);
    for (int k = 0; k < 12; ++k)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(at[k]));
    {
        auto d = chrono_types::make_shared<ChFieldDisplacement3D>();
        Fill(*d);
        ChFEModelDeformation m(d);
        auto e = Elements(m);
        std::vector<std::unique_ptr<ChVisualDataExtractorMatrix33Base>> x;
        x.emplace_back(new ChFEModelDeformation::ExtractDeformationGradientF);
        x.emplace_back(new ChFEModelDeformation::ExtractRightCauchyGreenC);
        x.emplace_back(new ChFEModelDeformation::ExtractLeftCauchyGreenB);
        x.emplace_back(new ChFEModelDeformation::ExtractGreenLagrangeStrain);
        x.emplace_back(new ChFEModelDeformation::ExtractEulerAlmansiStrain);
        x.emplace_back(new ChFEModelDeformation::ExtractStress2ndPiolaKirchhoff);
        x.emplace_back(new ChFEModelDeformation::ExtractStressCauchy);
        for (auto it = m.CreateIteratorOnElements(); !it->is_end(); it->next())
            for (unsigned int i = 0; i < it->get_element()->GetNumMaterialPoints(); ++i) {
                std::cout << 0 << ',' << (it->get_element() == e[0] ? 0 : 1) << ',' << i;
                for (auto& f : x)
                    PutM(f->Extract(it->get_data_per_matpoint_aux(i)));
                std::cout << '\n';
            }
    }
    {
        auto t = chrono_types::make_shared<ChFieldTemperature>();
        Fill(*t);
        ChFEModelThermal m(t);
        auto e = Elements(m);
        ChFEModelThermal::ExtractHeatFlux q;
        ChVisualDataExtractorVectorBase& qb = q;
        for (auto it = m.CreateIteratorOnElements(); !it->is_end(); it->next())
            for (unsigned int i = 0; i < it->get_element()->GetNumMaterialPoints(); ++i) {
                std::cout << 1 << ',' << (it->get_element() == e[0] ? 0 : 1) << ',' << i;
                PutV(qb.Extract(it->get_data_per_matpoint_aux(i)));
                std::cout << '\n';
            }
    }
    {
        auto t = chrono_types::make_shared<ChFieldTemperature>();
        auto d = chrono_types::make_shared<ChFieldDisplacement3D>();
        Fill(*t);
        Fill(*d);
        ChFEModelThermoDeformation m(t, d);
        m.material_thermalstress->SetThermalExpansionCoefficient(1e-4);
        m.material_thermalstress->SetRestTemperature(300);
        auto e = Elements(m);
        std::vector<std::unique_ptr<ChVisualDataExtractorMatrix33Base>> x;
        x.emplace_back(new ChFEModelThermoDeformation::ExtractDeformationGradientF);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractRightCauchyGreenC);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractLeftCauchyGreenB);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractGreenLagrangeStrain);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractEulerAlmansiStrain);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractStress2ndPiolaKirchhoff);
        x.emplace_back(new ChFEModelThermoDeformation::ExtractStressCauchy);
        ChFEModelThermoDeformation::ExtractHeatFlux q;
        ChVisualDataExtractorVectorBase& qb = q;
        for (auto it = m.CreateIteratorOnElements(); !it->is_end(); it->next())
            for (unsigned int i = 0; i < it->get_element()->GetNumMaterialPoints(); ++i) {
                std::cout << 2 << ',' << (it->get_element() == e[0] ? 0 : 1) << ',' << i;
                for (auto& f : x)
                    PutM(f->Extract(it->get_data_per_matpoint_aux(i)));
                PutV(qb.Extract(it->get_data_per_matpoint_aux(i)));
                std::cout << '\n';
            }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/extract.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/extract"
"$out/extract" > "$out/cpp.csv"
