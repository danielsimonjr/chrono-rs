#!/usr/bin/env bash
# Usage: bash peri-fracture.sh BUILD OUT [chrono_rs.wasm]
# Headless reduced demo_PERI_fracture.cpp. Use the demo's spacing, horizon,
# material, projectile density and speed, and time step. Start 0.5 mm into
# the central particle, omit the distant floor, and disable friction,
# restitution and penetration recovery to isolate brittle impact.
# Each CSV row is radius, step, time, surviving count, exposed count,
# vertical position and speed of sphere and center particle, cloud kinetic
# and elastic energies, center internal force Y on the incoming geometry,
# then sorted endpoint codes 75*min(i,j)+max(i,j) for newly broken bonds.
# Step zero lists every initial bond. Bullet's predictive envelopes are active.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-fracture.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include <algorithm>
#include <fstream>
#include <stdexcept>
#include <iomanip>
#include <map>
#include <set>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;

void impact(std::ostream& csv, double radius) {
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetGravitationalAcceleration({0, -9.81, 0});
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(25);
    solver->SetTolerance(1e-12);
    system.SetSolver(solver);
    system.SetMaxPenetrationRecoverySpeed(0);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.0002);
    ChCollisionModel::SetDefaultSuggestedMargin(0.0002);
    auto surface = chrono_types::make_shared<ChContactMaterialNSC>();
    surface->SetFriction(0.f);
    surface->SetRestitution(0.f);
    auto ball = chrono_types::make_shared<ChBodyEasySphere>(radius, 23000, false, true, surface);
    ball->SetPos({0, radius + 0.1675, 0});
    ball->SetPosDt({0, -40.5, 0});
    system.Add(ball);
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    system.Add(cloud);
    auto material = chrono_types::make_shared<ChMatterPeriBB>();
    material->SetYoungModulus(3e9);
    material->damping = 0.00001;
    material->max_stretch = 0.005;
    material->SetContactMaterial(surface);
    cloud->AddMatter(material);
    cloud->FillBox(material, {0.60, 0.36, 0.60}, 0.12, 1000., CSYSNORM, 1.6, 0.4, 0.);
    ChPeridynamics::SetupInitialBonds(&system, cloud);

    const auto& nodes = cloud->GetNodes();
    if (nodes.size() != 75 || material->GetNbonds() != 426)
        throw std::runtime_error("unexpected initial cloud");
    std::map<ChNodePeri*, int> index;
    for (size_t i = 0; i < nodes.size(); ++i)
        index[nodes[i].get()] = static_cast<int>(i);

    for (int step = 0; step <= 24; ++step) {
        if (step)
            system.DoStepDynamics(0.000025);
        std::set<int> reported;
        int surviving = 0;
        std::vector<double> family;
        double kinetic = 0;
        int boundary = 0;
        for (auto& node : nodes) {
            kinetic += 0.5 * node->GetMass() * node->GetPosDt().Length2();
            boundary += node->is_boundary;
            family.push_back(node->volume);
        }
        for (const auto& entry : material->GetMapOfBonds()) {
            const auto& bond = entry.second;
            int a = index.at(bond.nodeA), b = index.at(bond.nodeB);
            if (!step || bond.broken)
                reported.insert(75 * std::min(a, b) + std::max(a, b));
            if (!bond.broken) {
                ++surviving;
                family[a] += nodes[b]->volume;
                family[b] += nodes[a]->volume;
            }
        }
        // Recoverable elastic energy, reconstructed from the current C++
        // bond family by integrating the undamped force over extension.
        double elastic = 0;
        for (const auto& entry : material->GetMapOfBonds()) {
            const auto& bond = entry.second;
            if (bond.broken)
                continue;
            auto a = bond.nodeA;
            auto b = bond.nodeB;
            double c = 9 * material->k_bulk * (1 / family[index.at(a)] + 1 / family[index.at(b)]);
            double rest = (b->GetX0() - a->GetX0()).Length();
            double stretch = ((b->GetPos() - a->GetPos()).Length() - rest) / rest;
            elastic += 0.5 * c * stretch * stretch * a->volume * b->volume;
        }
        auto& center = nodes[42];
        csv << radius << ',' << step << ',' << system.GetChTime() << ',' << surviving << ',' << boundary
            << ',' << ball->GetPos().y() << ',' << ball->GetPosDt().y() << ',' << center->GetPos().y()
            << ',' << center->GetPosDt().y() << ',' << kinetic << ',' << elastic
            << ',' << (step ? center->F_peridyn.y() : 0.);
        for (int code : reported)
            csv << ',' << code;
        csv << '\n';
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    impact(csv, 0.7);
    impact(csv, 0.2);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" "$out/peri-fracture.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_fracture.mjs" "$3" "$out/peri-fracture.csv"
fi
