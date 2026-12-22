#!/usr/bin/env bash
# Usage: bash fea-element-load.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless, one row per evaluation, 17 significant digits:
#   0, points, density, g[3], volume, element density, Q[12]       ChLoaderGravity
#   1, face, points, pressure, positions[12], Q[9]                  ChLoaderPressure
#   2, points, g[3], pressure points, stiff                         defaults
# Gravity runs on a ChElementTetraCorot_4 with orders 1 to 5 and overriding
# densities -1 (keep), 0 and 2.5. Pressure runs on the four ChTetrahedronFace
# faces of the same element after a deformation, with orders 1 to 5, and then
# on a second element over the same nodes in the order 0, 2, 1, 3. The first
# element is right-handed (positive det[p1 - p0, p2 - p0, p3 - p0]); the
# second is left-handed, as ChMeshFileLoader builds the TetGen tetrahedra of
# data/fea/beam.ele. Positions list the nodes in element order. Q of a face lists
# the face nodes in ChTetrahedronFace::GetNode order. Last, order 1 on the
# undeformed element scaled by 1e-80 and 1e-100, where the squared length of
# the face normal (ChVector3::Length) is subnormal or zero.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/load.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>

#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChLoaderGravity.h"
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChTetrahedronFace.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    auto mesh = std::make_shared<ChMesh>();
    auto material = std::make_shared<ChContinuumElastic>();
    material->SetYoungModulus(400.);
    material->SetPoissonRatio(.25);
    material->SetDensity(7.5);
    const ChVector3d initial[] = {{.1, -.2, .3}, {1.2, .1, -.1}, {.2, 1.1, .2}, {.3, .2, 1.4}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 4> nodes;
    for (int i = 0; i < 4; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        mesh->AddNode(nodes[i]);
    }
    auto tetra = std::make_shared<ChElementTetraCorot_4>();
    tetra->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    tetra->SetMaterial(material);
    mesh->AddElement(tetra);
    auto left = std::make_shared<ChElementTetraCorot_4>();
    left->SetNodes(nodes[0], nodes[2], nodes[1], nodes[3]);
    left->SetMaterial(material);
    mesh->AddElement(left);
    mesh->InitializePhase(ChPhysicsItem::InitPhase::STRUCTURE);

    auto print = [](const ChVectorDynamic<>& v) {
        for (int i = 0; i < v.size(); ++i)
            std::cout << ',' << v(i);
    };
    const ChVector3d accelerations[] = {{0, -9.8, 0}, {.4, -.3, -9.81}};
    for (double density : {-1., 0., 2.5})
        for (const auto& g : accelerations)
            for (int points = 1; points <= 5; ++points) {
                auto loader = std::make_shared<ChLoaderGravity>(tetra, density);
                loader->SetNumIntPoints(points);
                loader->SetGravitationalAcceleration(g);
                loader->ComputeQ(nullptr, nullptr);
                std::cout << 0 << ',' << points << ',' << density << ',' << g.x() << ',' << g.y() << ','
                          << g.z() << ',' << tetra->GetVolume() << ',' << tetra->GetDensity();
                print(loader->Q);
                std::cout << '\n';
            }

    // Pressure follows the current positions.
    nodes[1]->SetPos(nodes[1]->GetPos() + ChVector3d(.15, -.05, .1));
    nodes[3]->SetPos(nodes[3]->GetPos() + ChVector3d(-.1, .2, -.25));
    for (const auto& element : {tetra, left})
        for (double pressure : {2.5, -1.25})
            for (int face_id = 0; face_id < 4; ++face_id)
                for (int points = 1; points <= 5; ++points) {
                    auto face = std::make_shared<ChTetrahedronFace>(element, static_cast<char>(face_id));
                    auto loader = std::make_shared<ChLoaderPressure>(face);
                    loader->SetPressure(pressure);
                    loader->SetIntegrationPoints(points);
                    loader->ComputeQ(nullptr, nullptr);
                    std::cout << 1 << ',' << face_id << ',' << points << ',' << pressure;
                    for (unsigned int i = 0; i < 4; ++i) {
                        const auto p = element->GetTetrahedronNode(i)->GetPos();
                        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
                    }
                    print(loader->Q);
                    std::cout << '\n';
                }

    for (double scale : {1e-80, 1e-100}) {
        std::array<std::shared_ptr<ChNodeFEAxyz>, 4> tiny_nodes;
        for (int i = 0; i < 4; ++i)
            tiny_nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i] * scale);
        auto tiny = std::make_shared<ChElementTetraCorot_4>();
        tiny->SetNodes(tiny_nodes[0], tiny_nodes[1], tiny_nodes[2], tiny_nodes[3]);
        for (int face_id = 0; face_id < 4; ++face_id) {
            auto loader = std::make_shared<ChLoaderPressure>(std::make_shared<ChTetrahedronFace>(tiny, static_cast<char>(face_id)));
            loader->SetPressure(2.5);
            loader->SetIntegrationPoints(1);
            loader->ComputeQ(nullptr, nullptr);
            std::cout << 1 << ',' << face_id << ',' << 1 << ',' << 2.5;
            for (const auto& node : tiny_nodes)
                std::cout << ',' << node->GetPos().x() << ',' << node->GetPos().y() << ',' << node->GetPos().z();
            print(loader->Q);
            std::cout << '\n';
        }
    }

    auto gravity = std::make_shared<ChLoaderGravity>(tetra);
    auto pressure = std::make_shared<ChLoaderPressure>(std::make_shared<ChTetrahedronFace>(tetra, 0));
    const auto g = gravity->GetGravitationalAcceleration();
    std::cout << 2 << ',' << gravity->GetNumIntPoints() << ',' << g.x() << ',' << g.y() << ',' << g.z() << ','
              << pressure->GetIntegrationPointsU() << ',' << pressure->IsStiff() << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/load.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/load"
"$out/load" > "$out/cpp.csv"
