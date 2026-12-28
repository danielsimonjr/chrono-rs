#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-pressure.sh BUILD OUT (shared Chrono_core, FEA enabled)
# OUT/cpp.csv uses 17 significant digits. The first column is the element size (4 or 8).
#   face >= 0: face, order, pressure (Pa), u, v, detJ, normal xyz, face node IDs, local Q (N).
#   face = -1: -1, step, time (s), positions, velocities, free-node residual, local Q.
# To recover field-pressure-legacy.csv, run against 1877b8c3cd and select
# awk -F, '$1 == 4 && $2 == 3' OUT/cpp.csv. Only local face 3 loads are archived.
# The reference shape belongs to ChNodeFEAfieldXYZ. Motion is in the displacement field.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pressure.cpp" <<'CPP'
#include <algorithm>
#include <iomanip>
#include <iostream>
#include "chrono/fea/ChLoaderPressure.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8Face.h"
#include "chrono/fea/multiphysics/ChFieldElementLoadableSurface.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4Face.h"
#include "chrono/fea/multiphysics/ChMaterial3DStressStVenant.h"
#include "chrono/fea/multiphysics/ChNodeFEAfieldXYZ.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;
using namespace chrono::fea;

void Put(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void Run(bool tetra) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
    sys.Add(field);
    auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
    model->material = chrono_types::make_shared<ChMaterial3DStressStVenant>(2e6, 0.25, 1000);
    sys.Add(model);

    using Points = std::vector<ChVector3d>;
    Points positions = tetra ? Points{VECT_X, VECT_Y, VECT_Z, VNULL}
                             : Points{VNULL, VECT_X, {1, 1, 0}, VECT_Y, VECT_Z, {1, 0, 1}, {1.2, 1, 1.3}, {0, 1, 1}};
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> nodes;
    for (const auto& p : positions) {
        auto node = chrono_types::make_shared<ChNodeFEAfieldXYZ>(p);
        field->AddNode(node);
        nodes.push_back(node);
    }
    std::shared_ptr<ChFieldElementVolume> element;
    if (tetra) {
        auto t = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        t->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        element = t;
    } else {
        auto h = chrono_types::make_shared<ChFieldElementHexahedron8>();
        h->SetNodes({nodes[0], nodes[1], nodes[2], nodes[3], nodes[4], nodes[5], nodes[6], nodes[7]});
        element = h;
    }
    model->AddElement(element);
    auto surface = [&](int face) {
        return chrono_types::make_shared<ChFieldElementLoadableSurface>(element->BuildFace(face, element), field);
    };
    for (int face = 0; face < (tetra ? 4 : 6); ++face) {
        auto side = surface(face);
        auto f = side->GetElement();
        for (int order : {1, 3}) {
            ChLoaderPressure loader(side);
            loader.SetPressure(order == 1 ? 2.0 : -3.25);
            loader.SetIntegrationPoints(order);
            loader.ComputeQ(nullptr, nullptr);
            ChMatrix33d J;
            double u = 0.3, v = tetra ? 0.2 : -0.2;
            std::cout << nodes.size() << ',' << face << ',' << order << ',' << loader.GetPressure()
                      << ',' << u << ',' << v << ',' << f->ComputeJ(ChVector3d(u, v, 0), J);
            Put(f->ComputeNormal(u, v));
            for (int i = 0; i < f->GetNumNodes(); ++i)
                std::cout << ',' << std::distance(nodes.begin(), std::find(nodes.begin(), nodes.end(), f->GetNode(i)));
            for (int i = 0; i < loader.Q.size(); ++i)
                std::cout << ',' << loader.Q(i);
            std::cout << '\n';
        }
    }

    // Face 0 has order [1,3,2], face 5 [4,5,6,7]. Both start with a fixed node.
    for (int i = 0; i < nodes.size(); ++i)
        field->NodeData(nodes[i]).SetFixed(tetra ? i != 2 : i <= 4);
    auto loader = chrono_types::make_shared<ChLoaderPressure>(surface(tetra ? 0 : 5));
    loader->SetPressure(1500);
    loader->SetIntegrationPoints(3);
    loader->SetStiff(tetra);
    auto loads = chrono_types::make_shared<ChLoadContainer>();
    loads->Add(chrono_types::make_shared<ChLoad>(loader));
    sys.Add(loads);
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.Setup();
    sys.Update();
    for (int step = 0; step <= 6; ++step) {
        if (step)
            sys.DoStepDynamics(0.002);
        ChVectorDynamic<> residual = ChVectorDynamic<>::Zero(sys.GetNumCoordsVelLevel());
        sys.LoadResidual_F(residual, 1.);
        std::cout << nodes.size() << ",-1," << step << ',' << sys.GetChTime();
        for (auto& n : nodes)
            Put(field->NodeData(n).GetPos());
        for (auto& n : nodes)
            Put(field->NodeData(n).GetPosDt());
        for (auto& n : nodes) {
            auto& d = field->NodeData(n);
            for (int j = 0; j < 3; ++j)
                std::cout << ',' << (d.IsFixed() ? 0. : residual(d.DataGetOffsetVelLevel() + j));
        }
        for (int i = 0; i < loader->Q.size(); ++i)
            std::cout << ',' << loader->Q(i);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    Run(true);
    Run(false);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/pressure.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pressure"
OMP_NUM_THREADS=1 "$out/pressure" > "$out/cpp.csv"
