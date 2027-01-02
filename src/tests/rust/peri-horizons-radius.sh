#!/usr/bin/env bash
# Usage: bash peri-horizons-radius.sh BUILD OUT [chrono_rs.wasm]
# The committed table is historical: ChMatterPeri::AddProximity,
# ChMatterPeriLinearElastic and ChMatterPeriLiquid now use the mean of the two
# horizons. The table checks HorizonRule::Compiled. This script now gives the
# same bond set in both runs, which differs from the table. Keep the committed
# table, or use a core from before that change to replay it.
# The scene of peri-horizons.sh with collision radii above half the
# horizon: collision factor 0.8 for the three nodes of horizon 0.6 m
# (radius 0.4 m) and 1.4 for the large ones (radius 0.7 m), and a sixth
# node of horizon 1.2 m at (0, -1.15, 0) (Fill mass 6 kg and volume 0.6 m^3,
# so again 1 kg and 0.1 m^3 per node). ChMatterPeriBase::
# ComputeCollisionStateChanges gives each node the envelope
# max(0, horizon/2 - radius), so the Bullet box of a node has the half size
# max(radius, horizon/2): a mixed pair is reported when its separation on
# every axis is at most 1.1 m, not 0.9 m. The pair at 0.95 m along x is
# then bonded when its large-horizon node has the lower address, and the
# pair at 1.15 m along y still never. Run 0 fills the small horizons first,
# run 1 the large ones first.
# Rows as in peri-horizons.sh, with the collision radius of each node after
# its horizon and address rank in the rows of step 0.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-horizons-radius.XXXXXXXX")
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
    std::vector<ChVector3d> large{{0.95, 0, 0}, {0.7, 0.7, 0}, {0.55, 1.0, 0.3}, {-0.5, -0.89, 0}, {-0.62, 0.5, 0.62}, {0, -1.15, 0}};
    auto fill_small = [&] { cloud->Fill(m, small, 0.5, 3, 0.3, 1.2, 0.8, CSYSNORM); };
    auto fill_large = [&] { cloud->Fill(m, large, 0.5, 6, 0.6, 2.4, 1.4, CSYSNORM); };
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
                std::cout << ',' << p->GetHorizonRadius() << ',' << r << ',' << p->GetCollisionRadius();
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
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-horizons-radius.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_horizons_radius.mjs" "$3" "$out/peri-horizons-radius.csv"
fi
