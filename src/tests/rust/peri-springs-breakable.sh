#!/usr/bin/env bash
# Usage: bash peri-springs-breakable.sh BUILD OUT
# Semi-implicit Euler steps of the real ChMatterPeriSpringsBreakable
# (k = 2000, r = 30). Each CSV row is case, step, node, position, velocity,
# F_peridyn from the force evaluation at the start of that step, the node
# volume and the number of bonds after the step. Case 0: the 3 x 2 x 2
# FillBox cloud of peri-materials.sh (spacing 0.5, horizon 0.8, node 0
# fixed, gravity (0, -9.81, 0)) with max_stretch 1, so no bond breaks: the
# forces are divided by the node volume. Case 1: two nodes 0.5 m apart that
# separate at 0.5 m/s with max_stretch 0.02 and no gravity: the bond breaks
# at step 4 and both node forces are zeroed. The run stops there: at step 5
# ComputeForces erases the broken bond inside its range loop
# (ChMatterPeriSprings.cpp:71) and the program crashes with a segmentation
# fault. Boundary flags are cleared before the collision models exist; the
# broken bond exposes its nodes, and the generator stops if a contact
# appears (none does).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-springs-breakable.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using namespace chrono::peridynamics;

static void run(std::ostream& csv, int id, ChVector3d size, double max_stretch, ChVector3d gravity, int steps) {
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetGravitationalAcceleration(gravity);
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetTimestepper(chrono_types::make_shared<ChTimestepperEulerSemiImplicit>(&system));
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(50);
    solver->SetTolerance(1e-15);
    system.SetSolver(solver);
    auto matter = chrono_types::make_shared<ChMatterPeriSpringsBreakable>();
    matter->k = 2000;
    matter->r = 30;
    matter->max_stretch = max_stretch;
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    system.Add(cloud);
    cloud->AddMatter(matter);
    cloud->FillBox(matter, size, 0.5, 1000, CSYSNORM, 1.6, 0.2, 0.);
    const auto& nodes = cloud->GetNodes();
    if (id == 0) {
        for (size_t i = 1; i < nodes.size(); ++i) {
            double s = static_cast<double>(i);
            nodes[i]->SetPosDt({0.3 * std::sin(1.7 * s), -0.2 * std::cos(1.3 * s), 0.05 * s - 0.25});
        }
        nodes[0]->SetFixed(true);
    } else {
        nodes[0]->SetPosDt({-0.25, 0, 0});
        nodes[1]->SetPosDt({0.25, 0, 0});
    }
    for (auto& n : nodes)
        n->is_boundary = false;
    ChPeridynamics::SetupInitialBonds(&system, cloud);
    for (int step = 1; step <= steps; ++step) {
        system.DoStepDynamics(0.002 * (id == 0) + 0.01 * (id == 1));
        // A broken bond marks its nodes as boundary; no contact may follow.
        if (system.GetNumContacts() != 0)
            throw std::runtime_error("contact");
        for (size_t i = 0; i < nodes.size(); ++i) {
            auto& n = nodes[i];
            auto p = n->GetPos();
            auto v = n->GetPosDt();
            auto f = n->F_peridyn;
            csv << id << ',' << step << ',' << i << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << v.x()
                << ',' << v.y() << ',' << v.z() << ',' << f.x() << ',' << f.y() << ',' << f.z() << ','
                << n->volume << ',' << matter->GetNbonds() << '\n';
        }
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    run(csv, 0, {1.5, 1.0, 1.0}, 1.0, {0, -9.81, 0}, 12);
    run(csv, 1, {1.0, 0.5, 0.5}, 0.02, {0, 0, 0}, 4);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" "$out/peri-springs-breakable.csv"
