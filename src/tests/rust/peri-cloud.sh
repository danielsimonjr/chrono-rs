#!/usr/bin/env bash
# Usage: bash peri-cloud.sh BUILD OUT [chrono_rs.wasm]
# The node masses of ChPeridynamics::Fill (the mass argument) and of the
# layered ChPeridynamics::FillBox (the initial density), two materials in one
# ChPeridynamics, and ChPeridynamics::ForceToRest, in a ChSystemNSC with
# Bullet collision and PSOR, steps of 1/128 s and gravity (0, -9.81, 0).
# Boundary flags are cleared before the collision models exist, so no
# contact acts; the generator stops if one appears.
# Scene 0: Fill of six sampled points into a ChMatterPeriBB (E 1e3 Pa,
# damping 0.01 s, no fracture) with spacing 0.5, total mass 3 kg, total
# volume 0.45 m³, horizon factor 1.6 and collision factor 0.3, in a frame at
# (1, 2, 3) turned 30 degrees about z, then Fill of three points into a
# ChMatterPeriSprings (k 400 N/m, r 2 N s/m) with mass 1 kg and volume 0.2
# m³ in the same frame; each node starts with its own velocity, and
# ForceToRest stops every node before step 16; 30 steps.
# Scene 1: the layered FillBox of a 3 x 1 x 1 m box (spacing 0.5, density
# 640, horizon factor 2.1, collision factor 0.375) into a ChMatterPeriBB
# (E 2e4 Pa, damping 0.002 s) of 1.25 m and a ChMatterPeriLinearElastic
# (E 5e4 Pa, Poisson 0.25) of 2 m, stretched at 0.4 x along x, with
# ForceToRest before step 21; 40 steps.
# Rows: scene, step, node count, then xyz and vxyz of each node; the rows of
# step 0 end with the mass (kg), volume (m³) and address rank of each node.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-cloud.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, -9.81, 0});
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(100);
    solver->SetTolerance(1e-12);
    sys.SetSolver(solver);
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    int steps = 30, rest = 16;
    if (scene == 0) {
        auto bb = chrono_types::make_shared<ChMatterPeriBB>();
        bb->SetYoungModulus(1e3);
        bb->damping = 0.01;
        bb->max_stretch = 1e30;
        cloud->AddMatter(bb);
        auto springs = chrono_types::make_shared<ChMatterPeriSprings>();
        springs->k = 400;
        springs->r = 2;
        cloud->AddMatter(springs);
        ChCoordsys<> frame(ChVector3d(1, 2, 3), QuatFromAngleZ(CH_PI / 6));
        std::vector<ChVector3d> first{{0, 0, 0}, {0.5, 0, 0}, {0, 0.5, 0}, {0.5, 0.5, 0.1}, {0.25, 0.2, 0.5},
                                      {0.7, 0.3, 0.4}};
        std::vector<ChVector3d> second{{1.5, 0, 0}, {2, 0.1, 0}, {1.8, 0.5, 0.2}};
        cloud->Fill(bb, first, 0.5, 3., 0.45, 1.6, 0.3, frame);
        cloud->Fill(springs, second, 0.5, 1., 0.2, 1.6, 0.3, frame);
    } else {
        auto bb = chrono_types::make_shared<ChMatterPeriBB>();
        bb->SetYoungModulus(2e4);
        bb->damping = 0.002;
        bb->max_stretch = 1e30;
        cloud->AddMatter(bb);
        auto linear = chrono_types::make_shared<ChMatterPeriLinearElastic>();
        linear->SetYoungModulusPoisson(5e4, 0.25);
        cloud->AddMatter(linear);
        cloud->FillBox({{bb, 1.25}, {linear, 2.0}}, ChVector3d(3, 1, 1), .5, 640., CSYSNORM, 2.1, .375, 0.);
        steps = 40;
        rest = 21;
    }
    const auto& nodes = cloud->GetNodes();
    for (size_t i = 0; i < nodes.size(); ++i) {
        double s = static_cast<double>(i);
        if (scene == 0)
            nodes[i]->SetPosDt({0.3 * std::sin(1.7 * s), -0.2 * std::cos(1.3 * s), 0.05 * s - 0.25});
        else
            nodes[i]->SetPosDt({0.4 * nodes[i]->GetPos().x(), 0, 0});
        nodes[i]->is_boundary = false;
    }
    ChPeridynamics::SetupInitialBonds(&sys, cloud);
    auto emit = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 0; step <= steps; ++step) {
        if (step == rest) cloud->ForceToRest();
        if (step) sys.DoStepDynamics(1. / 128.);
        if (sys.GetNumContacts()) throw std::runtime_error("contact");
        std::cout << scene << ',' << step << ',' << nodes.size();
        for (auto& p : nodes) {
            emit(p->GetPos());
            emit(p->GetPosDt());
        }
        if (!step)
            for (auto& p : nodes) {
                int r = 0;
                for (auto& q : nodes) r += q.get() < p.get();
                std::cout << ',' << p->GetMass() << ',' << p->volume << ',' << r;
            }
        std::cout << '\n';
    }
}
int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 2; i++) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriLinearElastic,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-cloud.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_cloud.mjs" "$3" "$out/peri-cloud.csv"
fi
