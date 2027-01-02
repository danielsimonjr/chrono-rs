#!/usr/bin/env bash
# Usage: bash peri-horizons.sh BUILD OUT [chrono_rs.wasm]
# The committed table is historical: ChMatterPeri::AddProximity,
# ChMatterPeriLinearElastic and ChMatterPeriLiquid now use the mean of the two
# horizons. The table checks HorizonRule::Compiled. This script now gives the
# same bond set in both runs, which differs from the table. Keep the committed
# table, or use a core from before that change to replay it.
# Nodes of two horizons in one matter: ChPeridynamics::Fill puts three
# points with horizon 0.6 m (spacing 0.5, horizon factor 1.2) and five with
# horizon 1.2 m (factor 2.4) into one ChMatterPeriLinearElastic (E 2e3 Pa,
# Poisson 0.25), each Fill with mass 1 kg per node and volume 0.1 m³ per
# node and collision factor 0.2. ChMatterPeri::AddProximity bonded a pair
# when the distance was at most the horizon of the node with the lower
# address and the Bullet broadphase reported
# it, which needs the boxes of half size horizon/2 to overlap on every
# axis. Run 0 fills the small horizons first, run 1 the large ones first;
# the allocator decides the addresses, and the two bond sets differ: a pair
# at 0.99 m is bonded only when its large-horizon node has the lower
# address, and a pair at 0.95 m along x never, whose separation exceeds the
# mean horizon 0.9 m on that axis. Each run takes 20 steps of 1/128 s with
# gravity (0, -9.81, 0) and its own initial velocities, in a ChSystemNSC
# with Bullet and PSOR; boundary flags are cleared, so no contact acts and
# the generator stops if one appears.
# Rows: run, step, node count, then xyz and vxyz of each node in creation
# order; the rows of step 0 then give the horizon and address rank of each
# node, the bond count and the bonded pairs in creation order (lower index
# first, sorted).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-horizons.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;

void run(int order) {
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
    auto m = chrono_types::make_shared<ChMatterPeriLinearElastic>();
    m->SetYoungModulusPoisson(2e3, 0.25);
    cloud->AddMatter(m);
    std::vector<ChVector3d> small{{0, 0, 0}, {0, 0.5, 0}, {0, 1.0, 0}};
    std::vector<ChVector3d> large{{0.95, 0, 0}, {0.7, 0.7, 0}, {0.55, 1.0, 0.3}, {-0.5, -0.89, 0}, {-0.62, 0.5, 0.62}};
    auto fill_small = [&] { cloud->Fill(m, small, 0.5, 3, 0.3, 1.2, 0.2, CSYSNORM); };
    auto fill_large = [&] { cloud->Fill(m, large, 0.5, 5, 0.5, 2.4, 0.2, CSYSNORM); };
    if (order == 0) {
        fill_small();
        fill_large();
    } else {
        fill_large();
        fill_small();
    }
    const auto& nodes = cloud->GetNodes();
    for (size_t i = 0; i < nodes.size(); ++i) {
        double s = static_cast<double>(i);
        nodes[i]->SetPosDt({0.2 * std::sin(1.3 * s), 0.1 * std::cos(0.7 * s), -0.05 * s});
        nodes[i]->is_boundary = false;
    }
    ChPeridynamics::SetupInitialBonds(&sys, cloud);
    std::map<ChNodePeri*, int> id;
    for (size_t i = 0; i < nodes.size(); ++i)
        id[nodes[i].get()] = (int)i;
    std::vector<std::pair<int, int>> bonds;
    for (auto& [k, b] : m->GetMapOfBonds()) {
        int a = id[b.nodeA], c = id[b.nodeB];
        bonds.push_back({std::min(a, c), std::max(a, c)});
    }
    std::sort(bonds.begin(), bonds.end());
    auto emit = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 0; step <= 20; ++step) {
        if (step) sys.DoStepDynamics(1. / 128.);
        if (sys.GetNumContacts()) throw std::runtime_error("contact");
        std::cout << order << ',' << step << ',' << nodes.size();
        for (auto& p : nodes) {
            emit(p->GetPos());
            emit(p->GetPosDt());
        }
        if (!step) {
            for (auto& p : nodes) {
                int r = 0;
                for (auto& q : nodes) r += q.get() < p.get();
                std::cout << ',' << p->GetHorizonRadius() << ',' << r;
            }
            std::cout << ',' << bonds.size();
            for (auto& [a, b] : bonds) std::cout << ',' << a << ',' << b;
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
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriLinearElastic,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-horizons.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_horizons.mjs" "$3" "$out/peri-horizons.csv"
fi
