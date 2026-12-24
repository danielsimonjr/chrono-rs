#!/usr/bin/env bash
# Usage: bash fea-hexa-pressure.sh BUILD OUT (FEA-enabled shared Chrono_core)
# ChLoaderPressure on ChHexahedronFace in a stepped ChMesh: two skewed ChElementHexaCorot_8 in a row (12 nodes, the
# x = 0 face fixed) and one curved ChElementHexaCorot_20 beside them (20 nodes, its x = 0 face fixed), ChContinuumElastic
# E = 2e4 Pa, nu = 0.3, density 1 kg/m^3, Rayleigh alpha 0.1 and beta 0.002, gravity (0, 0, -9.81). Four pressure loads in
# a ChLoadContainer: faces 1 and 5 of the second hexahedron of 8 nodes (3 and -2 Pa, 2 Gauss points per direction) and
# faces 2 and 4 of the hexahedron of 20 nodes (4 and 1.5 Pa, 3 points). Three runs with ChSolverSparseLU in a
# ChSystemSMC: DoStaticLinear (run 0), and 20 steps of 10 ms of ChTimestepperEulerImplicitLinearized with the loaders
# SetStiff(false) (run 1) and SetStiff(true) (run 2).
# The table, headerless, 17 significant digits: run, step, time, then position and velocity of the 32 nodes in order
# (the 12 nodes of the row by x, y, z lattice index, then the 20 nodes of the hexahedron of 20 nodes in element order).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pressure.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "chrono/fea/ChElementHexaCorot_20.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChHexahedronFace.h"
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/timestepper/ChTimestepper.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

static const int S[20][3] = {{-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1}, {-1, -1, 1}, {1, -1, 1}, {1, 1, 1},
                             {-1, 1, 1},   {0, -1, -1}, {1, 0, -1}, {0, 1, -1},  {-1, 0, -1}, {0, -1, 1}, {1, 0, 1},
                             {0, 1, 1},    {-1, 0, 1},  {-1, -1, 0}, {1, -1, 0}, {1, 1, 0},   {-1, 1, 0}};

static Vec Skew(const Vec& p) {
    return Vec(1.2 * p.x() + 0.15 * p.y() - 0.05 * p.z() + 0.04 * p.y() * p.z() + 0.5,
               0.9 * p.y() + 0.1 * p.x() + 0.03 * p.z() * p.x() - 0.2,
               1.1 * p.z() - 0.12 * p.x() + 0.06 * p.x() * p.y() + 0.1);
}

static void put(const Vec& v) { std::cout << "," << v.x() << "," << v.y() << "," << v.z(); }

static void run(int id) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(Vec(0, 0, -9.81));
    sys.SetNumThreads(1, 1, 1);
    auto material = chrono_types::make_shared<ChContinuumElastic>(2.0e4, 0.3, 1.0);
    material->SetRayleighDampingAlpha(0.1);
    material->SetRayleighDampingBeta(0.002);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (int i = 0; i <= 2; i++)
        for (int j = 0; j <= 1; j++)
            for (int k = 0; k <= 1; k++) {
                auto node = chrono_types::make_shared<ChNodeFEAxyz>(Skew(Vec(i, j, k)));
                node->SetFixed(i == 0);
                mesh->AddNode(node);
                nodes.push_back(node);
            }
    std::vector<std::shared_ptr<ChElementHexaCorot_8>> row;
    for (int e = 0; e < 2; e++) {
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (int c = 0; c < 8; c++)
            n.push_back(nodes[((e + (1 + S[c][0]) / 2) * 2 + (1 + S[c][1]) / 2) * 2 + (1 + S[c][2]) / 2]);
        auto el = chrono_types::make_shared<ChElementHexaCorot_8>();
        el->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7]);
        el->SetMaterial(material);
        mesh->AddElement(el);
        row.push_back(el);
    }
    std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
    for (int c = 0; c < 20; c++) {
        auto node = chrono_types::make_shared<ChNodeFEAxyz>(
            Skew(Vec(0.5 * (S[c][0] + 1), 0.5 * (S[c][1] + 1) + 3, 0.5 * (S[c][2] + 1))));
        node->SetFixed(S[c][0] == -1);
        mesh->AddNode(node);
        nodes.push_back(node);
        n.push_back(node);
    }
    auto solid = chrono_types::make_shared<ChElementHexaCorot_20>();
    solid->SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9], n[10], n[11], n[12], n[13], n[14],
                    n[15], n[16], n[17], n[18], n[19]);
    solid->SetMaterial(material);
    mesh->AddElement(solid);
    sys.Add(mesh);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(loads);
    auto add = [&](std::shared_ptr<ChElementHexahedron> el, int face, double pressure, int points) {
        auto loader = chrono_types::make_shared<ChLoaderPressure>(chrono_types::make_shared<ChHexahedronFace>(el, char(face)));
        loader->SetPressure(pressure);
        loader->SetIntegrationPoints(points);
        loader->SetStiff(id == 2);
        auto load = chrono_types::make_shared<ChLoad>(loader);
        loads->Add(load);
    };
    add(row[1], 1, 3., 2);
    add(row[1], 5, -2., 2);
    add(solid, 2, 4., 3);
    add(solid, 4, 1.5, 3);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto print = [&](int step) {
        std::cout << id << "," << step << "," << sys.GetChTime();
        for (auto& node : nodes) {
            put(node->GetPos());
            put(node->GetPosDt());
        }
        std::cout << "\n";
    };
    if (id == 0) {
        if (!sys.DoStaticLinear())
            throw std::runtime_error("static solve failed");
        print(0);
        return;
    }
    for (int step = 1; step <= 20; step++) {
        sys.DoStepDynamics(0.01);
        print(step);
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 3; id++)
        run(id);
    return 0;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pressure.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pressure"
"$out/pressure" > "$out/fea-hexa-pressure.csv"
