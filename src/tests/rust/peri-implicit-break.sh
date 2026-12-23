#!/usr/bin/env bash
# Usage: bash peri-implicit-break.sh BUILD OUT [chrono_rs.wasm]
# The step in which a bond of the real ChMatterPeriBBimplicit breaks. Two
# nodes 1 m apart (ChPeridynamics::Fill, spacing 1, 1 kg and 1e-3 m^3 per
# node, horizon factor 1.5, collision factor 0.2) are held by a
# ChMatterPeriBBimplicit (E 1e5 Pa, no damping, max_stretch_fracture 0.005,
# max_stretch_break 0.01) and by a stiff ChMatterPeriSprings (k 3e4 N/m,
# r 0) added after it, in a ChSystemNSC with Euler implicit linearized,
# PSOR (10000 iterations, tolerance 1e-15) and Bullet, steps of 0.01 s and
# no gravity. The nodes start at -1 and +1 m/s along x. Step 1 stretches
# the bond past max_stretch_break. In step 2 ComputeForces marks it BROKEN,
# but its constraint row stays in the descriptor with the push-only box of
# a fracture until the Setup of the next step erases it
# (ChMatterPeriBBimplicit.cpp:109-133): the spring pulls the nodes together
# faster than the row allows, so the row of the broken bond pushes. The run
# stops after step 2: the next Setup erases the bond inside its range loop
# (ChMatterPeriBBimplicit.cpp:131). Boundary flags are cleared before the
# collision models exist; the generator stops if a contact appears.
# Rows: step, active, fractured and broken implicit bonds, then xyz and vxyz
# of each node in creation order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-implicit-break.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;
using namespace chrono::peridynamics;
using State = ChMatterDataPerBondBBimplicit::bond_state;

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetGravitationalAcceleration({0, 0, 0});
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(10000);
    solver->SetTolerance(1e-15);
    sys.SetSolver(solver);
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    sys.Add(cloud);
    auto m = chrono_types::make_shared<ChMatterPeriBBimplicit>();
    m->SetYoungModulus(1e5);
    m->damping = 0;
    m->max_stretch_fracture = 0.005;
    m->max_stretch_break = 0.01;
    cloud->AddMatter(m);
    auto s = chrono_types::make_shared<ChMatterPeriSprings>();
    s->k = 3e4;
    s->r = 0;
    cloud->AddMatter(s);
    std::vector<ChVector3d> points{{0, 0, 0}, {1, 0, 0}};
    cloud->Fill(m, points, 1., 2., 2e-3, 1.5, 0.2, CSYSNORM);
    const auto& nodes = cloud->GetNodes();
    for (size_t i = 0; i < nodes.size(); ++i) {
        s->AddNode(nodes[i]);
        nodes[i]->SetPosDt({i ? 1. : -1., 0, 0});
        nodes[i]->is_boundary = false;
    }
    ChPeridynamics::SetupInitialBonds(&sys, cloud);
    if (m->GetNbonds() != 1 || s->GetNbonds() != 1) throw std::runtime_error("bonds");
    auto emit = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int step = 0; step <= 2; ++step) {
        if (step) sys.DoStepDynamics(0.01);
        if (sys.GetNumContacts()) throw std::runtime_error("contact");
        int counts[3] = {0, 0, 0};
        for (auto& [k, b] : m->GetMapOfBonds())
            ++counts[b.state == State::ACTIVE ? 0 : b.state == State::FRACTURED ? 1 : 2];
        std::cout << step << ',' << counts[0] << ',' << counts[1] << ',' << counts[2];
        for (auto& p : nodes) {
            emit(p->GetPos());
            emit(p->GetPosDt());
        }
        std::cout << '\n';
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBBimplicit,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" > "$out/peri-implicit-break.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/peri_implicit_break.mjs" "$3" "$out/peri-implicit-break.csv"
fi
