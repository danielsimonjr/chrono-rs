#!/usr/bin/env bash
# Usage: bash peri-bb-implicit.sh BUILD OUT
# Steps of the real ChMatterPeriBBimplicit (Young's modulus 3e3 Pa,
# damping 0.01) on the 3 x 2 x 2 FillBox cloud of peri-materials.sh with
# Euler implicit linearized and PSOR (10000 iterations, tolerance 1e-15).
# Node 0 is fixed and gravity is (0, -9.81, 0). Each CSV row is case, step,
# node, position, velocity, F_peridyn, node volume and the number of bonds.
# Case 0: no fracture, 12 steps. Case 1: max_stretch_fracture 0.002 and
# max_stretch_break 0.004, 4 steps: bonds fracture and break, and at step 5
# Setup erases the broken bonds inside its range loop
# (ChMatterPeriBBimplicit.cpp:131) and the program crashes with a
# segmentation fault. Boundary flags are cleared before the collision
# models exist; a broken bond exposes its nodes, and the generator stops if
# a contact appears (none does).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-bb-implicit.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBBimplicit.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using namespace chrono::peridynamics;

static void run(std::ostream& csv, int id, double fracture, double brk, int steps) {
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetGravitationalAcceleration({0, -9.81, 0});
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(10000);
    solver->SetTolerance(1e-15);
    system.SetSolver(solver);
    auto matter = chrono_types::make_shared<ChMatterPeriBBimplicit>();
    matter->SetYoungModulus(3e3);
    matter->damping = 0.01;
    matter->max_stretch_fracture = fracture;
    matter->max_stretch_break = brk;
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    system.Add(cloud);
    cloud->AddMatter(matter);
    cloud->FillBox(matter, {1.5, 1.0, 1.0}, 0.5, 1000, CSYSNORM, 1.6, 0.2, 0.);
    const auto& nodes = cloud->GetNodes();
    for (size_t i = 1; i < nodes.size(); ++i) {
        double s = static_cast<double>(i);
        nodes[i]->SetPosDt({0.3 * std::sin(1.7 * s), -0.2 * std::cos(1.3 * s), 0.05 * s - 0.25});
    }
    nodes[0]->SetFixed(true);
    for (auto& n : nodes)
        n->is_boundary = false;
    ChPeridynamics::SetupInitialBonds(&system, cloud);
    for (int step = 1; step <= steps; ++step) {
        system.DoStepDynamics(0.002);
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
    run(csv, 0, 1e30, 1e30, 12);
    run(csv, 1, 0.002, 0.004, 4);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBBimplicit,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" "$out/peri-bb-implicit.csv"
