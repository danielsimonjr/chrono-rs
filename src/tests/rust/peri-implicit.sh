#!/usr/bin/env bash
# Usage: bash peri-implicit.sh BUILD OUT [chrono_rs.wasm]
# The real ChMatterPeriBBimplicit alone and in a ChPeridynamics with other
# matters, in a ChSystemNSC with Euler implicit linearized, PSOR (10000
# iterations, tolerance 1e-15) and Bullet collision, steps of 0.002 s and
# gravity (0, -9.81, 0). Boundary flags are cleared before the collision
# models exist, so no contact acts; the generator stops if one appears.
# Scene 0: the 1.5 x 1 x 1 m FillBox of peri-bb-implicit.sh (spacing 0.5,
# density 1000, horizon factor 1.6, collision factor 0.2) with node 0 fixed
# and the same initial velocities, Young's modulus 3e3 Pa, no damping
# (IntLoadConstraint_C with alpha 0) and max_stretch_fracture 0.002 with no
# break: bonds fracture and then only push; 40 steps.
# Scene 1: the layered FillBox of a 3 x 1 x 1 m box (spacing 0.5, density
# 800, horizon factor 2.1, collision factor 0.375, compiled layer ends) with
# an implicit layer of 1.25 m (E 5e4 Pa, damping 0.002 s, fracture 0.004,
# no break) and an explicit ChMatterPeriBB layer of 2 m (E 2e4 Pa, damping
# 0.002 s, no fracture), stretched at 0.4 x along x; 40 steps.
# Scene 2: the same box in three layers of 1 m: ChMatterPeriLinearElastic
# (E 2e4 Pa, Poisson 0.25), ChMatterPeriBBimplicit (E 3e4 Pa, damping
# 0.01 s, fracture 0.003, break 0.006) and ChMatterPeriSpringsBreakable
# (k 2000 N/m, r 30 N s/m, stretch limit 0.5), stretched at 1.2 x along x.
# Implicit bonds fracture, and the run stops at the step in which one
# breaks: at the next step ChMatterPeriBBimplicit::Setup erases the broken
# bond inside its range loop (ChMatterPeriBBimplicit.cpp:131) and the
# program crashes.
# Rows: scene, step, matter count, for each matter the active and the
# fractured bonds (intact bonds and 0 for a matter without fracture), node
# count, then xyz and vxyz of each node; the rows of step 0 end with the
# rank of each node address, which orders the endpoints of a bond.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-implicit.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
using State = ChMatterDataPerBondBBimplicit::bond_state;

void run(int scene) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, -9.81, 0});
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(10000);
    solver->SetTolerance(1e-15);
    sys.SetSolver(solver);
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    // Each matter reports its active and fractured bonds, and whether one broke.
    std::vector<std::function<std::pair<int, int>()>> counts;
    std::vector<std::shared_ptr<ChMatterPeriBBimplicit>> implicit;
    auto bbi = [&](double e, double damping, double fracture, double brk) {
        auto m = chrono_types::make_shared<ChMatterPeriBBimplicit>();
        m->SetYoungModulus(e);
        m->damping = damping;
        m->max_stretch_fracture = fracture;
        m->max_stretch_break = brk;
        cloud->AddMatter(m);
        implicit.push_back(m);
        counts.push_back([m] {
            int active = 0, fractured = 0;
            for (auto& [k, b] : m->GetMapOfBonds()) {
                active += b.state == State::ACTIVE;
                fractured += b.state == State::FRACTURED;
            }
            return std::make_pair(active, fractured);
        });
        return m;
    };
    auto bb = [&](double e, double damping) {
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        m->SetYoungModulus(e);
        m->damping = damping;
        m->max_stretch = 1e30;
        cloud->AddMatter(m);
        counts.push_back([m] { return std::make_pair((int)m->GetNbonds(), 0); });
        return m;
    };
    double stretch = 0.4;
    if (scene == 0) {
        auto m = bbi(3e3, 0, 0.002, 1e30);
        cloud->FillBox(m, {1.5, 1.0, 1.0}, 0.5, 1000, CSYSNORM, 1.6, 0.2, 0.);
    } else if (scene == 1) {
        auto a = bbi(5e4, 0.002, 0.004, 1e30);
        auto b = bb(2e4, 0.002);
        cloud->FillBox({{a, 1.25}, {b, 2.0}}, ChVector3d(3, 1, 1), .5, 800., CSYSNORM, 2.1, .375, 0.);
    } else {
        auto a = chrono_types::make_shared<ChMatterPeriLinearElastic>();
        a->SetYoungModulusPoisson(2e4, .25);
        cloud->AddMatter(a);
        counts.push_back([a] { return std::make_pair((int)a->GetNbonds(), 0); });
        auto b = bbi(3e4, 0.01, 0.003, 0.006);
        auto c = chrono_types::make_shared<ChMatterPeriSpringsBreakable>();
        c->k = 2000;
        c->r = 30;
        c->max_stretch = 0.5;
        cloud->AddMatter(c);
        counts.push_back([c] {
            int n = 0;
            for (auto& [k, bond] : c->GetMapOfBonds()) n += !bond.broken;
            return std::make_pair(n, 0);
        });
        cloud->FillBox({{a, 1.}, {b, 1.}, {c, 1.}}, ChVector3d(3, 1, 1), .5, 800., CSYSNORM, 2.1, .375, 0.);
        stretch = 1.2;
    }
    const auto& nodes = cloud->GetNodes();
    for (size_t i = 0; i < nodes.size(); ++i) {
        double s = static_cast<double>(i);
        if (scene == 0) {
            if (i) nodes[i]->SetPosDt({0.3 * std::sin(1.7 * s), -0.2 * std::cos(1.3 * s), 0.05 * s - 0.25});
        } else {
            nodes[i]->SetPosDt({stretch * nodes[i]->GetPos().x(), 0, 0});
        }
        nodes[i]->is_boundary = false;
    }
    if (scene == 0) nodes[0]->SetFixed(true);
    ChPeridynamics::SetupInitialBonds(&sys, cloud);
    auto emit = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 0; step <= 40; ++step) {
        if (step) sys.DoStepDynamics(0.002);
        if (sys.GetNumContacts()) throw std::runtime_error("contact");
        std::cout << scene << ',' << step << ',' << counts.size();
        for (auto& f : counts) {
            auto [active, fractured] = f();
            std::cout << ',' << active << ',' << fractured;
        }
        std::cout << ',' << nodes.size();
        for (auto& p : nodes) {
            emit(p->GetPos());
            emit(p->GetPosDt());
        }
        if (!step)
            for (auto& p : nodes) {
                int r = 0;
                for (auto& q : nodes) r += q.get() < p.get();
                std::cout << ',' << r;
            }
        std::cout << '\n';
        bool broken = false;
        for (auto& m : implicit)
            for (auto& [k, b] : m->GetMapOfBonds()) broken |= b.state == State::BROKEN;
        if (broken) break;
    }
}
int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 3; i++) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriBBimplicit,ChMatterPeriLinearElastic,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-implicit.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_implicit.mjs" "$3" "$out/peri-implicit.csv"
fi
