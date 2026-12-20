#!/usr/bin/env bash
# Generate a swept shell self-contact trace with an FEA-enabled Chrono_core.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ -n ${3:-} && $3 != --slide ]]; then
    echo "Usage: $0 BUILD OUT [--slide]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/self.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"

using namespace chrono;
using namespace chrono::fea;

int main(int argc, char** argv) {
    if (argc != 3)
        return 1;
    const bool slide = std::string(argv[2]) == "--slide";
    std::ofstream csv(argv[1]);
    csv.exceptions(std::ios::badbit | std::ios::failbit);
    csv << std::setprecision(17);
    constexpr double d = 1. / 32.;
    constexpr double dt = 1. / 1024.;
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.UseMaterialProperties(false);
    sys.SetContactForceModel(ChSystemSMC::Hooke);
    sys.SetTangentialDisplacementModel(ChSystemSMC::OneStep);
    sys.SetContactStiff(false);
    sys.SetTimestepper(std::make_shared<ChTimestepperEulerSemiImplicit>(&sys));
    sys.SetSolver(std::make_shared<ChSolverLumped>());

    auto mesh = std::make_shared<ChMesh>();
    mesh->SetAutomaticGravity(false);
    auto elastic = std::make_shared<ChElasticityKirchhoffIsothropic>(1000., 0.);
    auto material = std::make_shared<ChMaterialShellKirchhoff>(elastic);
    material->SetDensity(60.);
    const ChVector3d positions[] = {
        {-1, -1, 0}, {1, -1, 0}, {0, 1, 0},
        {0, 0, d}, {0.5, 0, 0.5 + d}, {0, 0.5, 0.5 + d}
    };
    std::array<std::shared_ptr<ChNodeFEAxyz>, 6> nodes;
    for (int i = 0; i < 6; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(positions[i]);
        nodes[i]->SetMass(0.);  // Only the shell contributes mass.
        if (slide && i >= 3)
            nodes[i]->SetPosDt(ChVector3d(0.25, 0., -0.125));
        mesh->AddNode(nodes[i]);
    }
    for (int i : {0, 3}) {
        auto face = std::make_shared<ChElementShellBST>();
        face->SetNodes(nodes[i], nodes[i+1], nodes[i+2], nullptr, nullptr, nullptr);
        face->AddLayer(0.1, 0., material);
        mesh->AddElement(face);
    }

    auto contact = std::make_shared<ChContactMaterialSMC>();
    contact->SetKn(128);
    contact->SetKt(4096);
    contact->SetGn(0);
    contact->SetGt(0);
    contact->SetFriction(0.5f);
    contact->SetRestitution(0.4f);
    auto skin = std::make_shared<ChContactSurfaceMesh>(contact);
    skin->AddFacesFromBoundary(*mesh, d, true);
    mesh->AddContactSurface(skin);
    sys.Add(mesh);
    // Preserve the winding, +Z on the base and (-1,-1,1)/sqrt(3) at the tip.
    if (skin->GetTrianglesXYZ().size() != 2)
        throw std::runtime_error("Expected two contact triangles");
    for (int i = 0; i < 6; ++i)
        if (skin->GetTrianglesXYZ()[i / 3]->GetNode(i % 3) != nodes[i])
            throw std::runtime_error("Unexpected contact triangle order");

    for (int step = 0; step < 256; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Step failed");
        if (step == 0) {
            if (sys.GetNumContacts() != 1)
                throw std::runtime_error("Expected one initial swept tip contact");
            ChVectorDynamic<> mass = ChVectorDynamic<>::Zero(18);
            double error = 0.;
            sys.LoadLumpedMass_Md(mass, error, 1.);
            for (int i = 0; i < 18; ++i) {
                double expected = i < 9 ? 4. : std::sqrt(3.) / 4.;
                if (!(std::abs(mass(i) - expected) < 1e-12))
                    throw std::runtime_error("Unexpected shell mass");
            }
            std::cerr << std::setprecision(17) << "BST mass per node (kg): "
                      << mass(0) << ", " << mass(9) << '\n';
        }
        csv << step << ',' << sys.GetNumContacts();
        for (const auto& node : nodes) {
            for (const auto& v : {node->GetPos(), node->GetPosDt()}) {
                if (!std::isfinite(v.Length()))
                    throw std::runtime_error("Non-finite node state");
                csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
            }
        }
        csv << '\n';
    }
    csv.close();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" -c "$out/self.cpp" -o "$out/self.o"
"${CXX:-$compiler}" "$out/self.o" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_core -o "$out/self"
"$out/self" "$out/cpp.csv" "${3:-}"
