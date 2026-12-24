#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-models.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the bookkeeping of the field
# models of chrono/fea/multiphysics (model 1 ChFEModelThermal, 2
# ChFEModelDeformation, 3 ChFEModelThermoDeformation) on twelve
# ChNodeFEAfieldXYZ nodes: 0 to 3 at the origin and the unit points of y, x
# and z, 4 to 11 the corners of the cube [1, 2]³ in hexahedron order, with
# the elements
# A = tetrahedron (0, 1, 2, 3), B = tetrahedron (1, 2, 3, 4) sharing three
# nodes with A, and C = hexahedron (4, 5, ..., 11) sharing node 4 with B.
# The temperature (T, the velocity-level state) of node k is 20 + k with
# heat load k/10; its position is
# the reference plus (k/100, 0, −k/100), its speed (k, −k, k/2) and its load
# (k, 0, −k); node 2 is fixed in every field.
#  0, model, stage (0 before adding, 1 after adding, 2 after SetupInitial,
#     3 after RemoveElement(B) and InitialDataSetup), IsElementAdded of A, B
#     and C, GetNumFields, GetNumPerNodeCoordsPosLevel,
#     GetNumPerNodeCoordsVelLevel, GetNumNodes
#  1, model, element (0 A, 2 C) of CreateIteratorOnElements after stage 3,
#     GetNumNodes of get_element, then for each node of the element and each
#     field the State of get_data_per_node (rows in map order)
#  2, model, field, GetField(field): GetNumNodes, GetNumFieldCoordsPosLevel,
#     then for each node k: k, IsFixed, State, StateDt and Load (rows in map
#     order)
#  3, model, the getters of GetMaterial (1: GetThermalConductivity,
#     GetSpecificHeatCapacity, GetDensity; 2: GetYoungModulus,
#     GetPoissonRatio, GetDensity; 3: GetThermalExpansionCoefficient,
#     GetRestTemperature, GetDensity), then GetAutomaticGravity before and
#     after SetAutomaticGravity(true, (0, 0, −9.81), 2) (0 for model 1)
#  4, model, IsElementAdded(A) after ElementData(A) on an empty model
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/models.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFEModelThermal.h"
#include "chrono/fea/multiphysics/ChFEModelThermoDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChMaterial3DThermalLinear.h"

using namespace chrono;
using namespace chrono::fea;
using Node = std::shared_ptr<ChNodeFEAfieldXYZ>;

// The models with their protected GetMaterial made public.
struct Thermal : ChFEModelThermal {
    using ChFEModelThermal::ChFEModelThermal;
    using ChFEModelThermal::GetMaterial;
};
struct Deformation : ChFEModelDeformation {
    using ChFEModelDeformation::ChFEModelDeformation;
    using ChFEModelDeformation::GetMaterial;
};
struct ThermoDeformation : ChFEModelThermoDeformation {
    using ChFEModelThermoDeformation::ChFEModelThermoDeformation;
    using ChFEModelThermoDeformation::GetMaterial;
};

std::vector<Node> nodes;
std::map<ChNodeFEAbase*, int> index_of;

void Put(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); ++i)
        std::cout << ',' << v(i);
}

void Fill(ChFieldBase& field) {
    for (int k = 0; k < (int)nodes.size(); ++k) {
        field.AddNode(nodes[k]);
        auto d = field.GetNodeDataPointer(nodes[k]);
        if (auto t = dynamic_cast<ChFieldDataTemperature*>(d)) {
            t->T() = 20 + k;
            t->Load()(0) = k / 10.0;
        } else if (auto p = dynamic_cast<ChFieldDataPos3D*>(d)) {
            p->SetPos(*nodes[k] + ChVector3d(k / 100.0, 0, -k / 100.0));
            p->SetPosDt(ChVector3d(k, -k, k / 2.0));
            p->SetLoad(ChVector3d(k, 0, -k));
        }
        d->SetFixed(k == 2);
    }
}

void Stage(int model, int stage, ChFEModel& m, const std::vector<std::shared_ptr<ChFieldElement>>& e) {
    std::cout << 0 << ',' << model << ',' << stage << ',' << m.IsElementAdded(e[0]) << ',' << m.IsElementAdded(e[1]) << ','
              << m.IsElementAdded(e[2]) << ',' << m.GetNumFields() << ',' << m.GetNumPerNodeCoordsPosLevel() << ','
              << m.GetNumPerNodeCoordsVelLevel() << ',' << m.GetNumNodes() << '\n';
}

template <class M>
void Run(int model, M& m) {
    auto a = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    a->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    auto b = chrono_types::make_shared<ChFieldElementTetrahedron4>();
    b->SetNodes(nodes[1], nodes[2], nodes[3], nodes[4]);
    auto c = chrono_types::make_shared<ChFieldElementHexahedron8>();
    c->SetNodes({nodes[4], nodes[5], nodes[6], nodes[7], nodes[8], nodes[9], nodes[10], nodes[11]});
    std::vector<std::shared_ptr<ChFieldElement>> e = {a, b, c};
    Stage(model, 0, m, e);
    for (auto& x : e)
        m.AddElement(x);
    Stage(model, 1, m, e);
    m.SetupInitial();
    Stage(model, 2, m, e);
    m.RemoveElement(b);
    m.InitialDataSetup();
    Stage(model, 3, m, e);
    for (auto it = m.CreateIteratorOnElements(); !it->is_end(); it->next()) {
        auto el = it->get_element();
        std::cout << 1 << ',' << model << ',' << (el == a ? 0 : el == b ? 1 : 2) << ',' << el->GetNumNodes();
        for (unsigned int i = 0; i < el->GetNumNodes(); ++i)
            for (int f = 0; f < m.GetNumFields(); ++f)
                Put(it->get_data_per_node(i, f)->State());
        std::cout << '\n';
    }
    for (int f = 0; f < m.GetNumFields(); ++f) {
        auto field = m.GetField(f);
        std::cout << 2 << ',' << model << ',' << f << ',' << field->GetNumNodes() << ','
                  << field->GetNumFieldCoordsPosLevel();
        for (auto it = field->CreateIteratorOnNodes(); !it->is_end(); it->next()) {
            auto* d = &it->get().second;
            std::cout << ',' << index_of[it->get().first.get()] << ',' << d->IsFixed();
            Put(d->State());
            Put(d->StateDt());
            Put(d->Load());
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    std::vector<ChVector3d> at = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {1, 1, 1}, {2, 1, 1},
                                  {2, 2, 1}, {1, 2, 1}, {1, 1, 2}, {2, 1, 2}, {2, 2, 2}, {1, 2, 2}};
    for (int k = 0; k < 12; ++k) {
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(at[k]));
        index_of[nodes.back().get()] = k;
    }
    {
        auto t = chrono_types::make_shared<ChFieldTemperature>();
        Fill(*t);
        Thermal m(t);
        Run(1, m);
        auto mat = std::dynamic_pointer_cast<ChMaterial3DThermalLinear>(m.GetMaterial());
        std::cout << 3 << ',' << 1 << ',' << mat->GetThermalConductivity() << ',' << mat->GetSpecificHeatCapacity() << ','
                  << mat->GetDensity() << ",0,0\n";
    }
    {
        auto d = chrono_types::make_shared<ChFieldDisplacement3D>();
        Fill(*d);
        Deformation m(d);
        Run(2, m);
        auto mat = std::dynamic_pointer_cast<ChMaterial3DStressStVenant>(m.GetMaterial());
        std::cout << 3 << ',' << 2 << ',' << mat->GetYoungModulus() << ',' << mat->GetPoissonRatio() << ','
                  << mat->GetDensity() << ',' << m.GetAutomaticGravity();
        m.SetAutomaticGravity(true, ChVector3d(0, 0, -9.81), 2);
        std::cout << ',' << m.GetAutomaticGravity() << '\n';
    }
    {
        auto t = chrono_types::make_shared<ChFieldTemperature>();
        auto d = chrono_types::make_shared<ChFieldDisplacement3D>();
        Fill(*t);
        Fill(*d);
        ThermoDeformation m(t, d);
        Run(3, m);
        auto mat = std::dynamic_pointer_cast<ChMaterial3DThermalStress>(m.GetMaterial());
        std::cout << 3 << ',' << 3 << ',' << mat->GetThermalExpansionCoefficient() << ',' << mat->GetRestTemperature()
                  << ',' << mat->GetDensity() << ',' << m.GetAutomaticGravity();
        m.SetAutomaticGravity(true, ChVector3d(0, 0, -9.81), 2);
        std::cout << ',' << m.GetAutomaticGravity() << '\n';
    }
    {
        auto t = chrono_types::make_shared<ChFieldTemperature>();
        Thermal m(t);
        auto a = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        a->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        m.ElementData(a);
        std::cout << 4 << ',' << 1 << ',' << m.IsElementAdded(a) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/models.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/models"
"$out/models" > "$out/cpp.csv"
