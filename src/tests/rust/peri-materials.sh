#!/usr/bin/env bash
# Usage: bash peri-materials.sh BUILD OUT
# Semi-implicit Euler steps of a 3 x 2 x 2 FillBox cloud (spacing 0.5,
# horizon 0.8) with the real ChMatterPeriSprings, ChMatterPeriLinearElastic,
# ChMatterPeriBB and ChMatterPeriLiquid. Node 0 is fixed, gravity is
# (0, -9.81, 0) and every node starts with its own velocity. Each CSV row is
# case, step, node, position, velocity, F_peridyn from the force evaluation
# at the start of that step, and the node volume. Cases: 0 springs; 1 linear
# elastic from Young's modulus and Poisson's ratio; 2 linear elastic from
# Young's and shear moduli; 3 bond-based with damping and no fracture;
# 4 liquid with pressure and viscosity. The last column is the rank of the
# node address, which orders each bond's endpoints. Boundary flags are cleared before
# the collision models exist, so nodes bond through point shapes and no
# contact constraint acts; the generator stops if a contact appears.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-materials.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include "chrono_peridynamics/ChMatterPeriLinearElastic.h"
#include "chrono_peridynamics/ChMatterPeriLiquid.h"
#include "chrono_peridynamics/ChMatterPeriSprings.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using namespace chrono::peridynamics;

static void run(std::ostream& csv, int id, std::shared_ptr<ChMatterPeriBase> matter, double density, double dt,
                int steps) {
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetGravitationalAcceleration({0, -9.81, 0});
    system.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    system.SetTimestepper(chrono_types::make_shared<ChTimestepperEulerSemiImplicit>(&system));
    auto solver = chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(50);
    solver->SetTolerance(1e-15);
    system.SetSolver(solver);
    auto cloud = chrono_types::make_shared<ChPeridynamics>();
    system.Add(cloud);
    cloud->AddMatter(matter);
    cloud->FillBox(matter, {1.5, 1.0, 1.0}, 0.5, density, CSYSNORM, 1.6, 0.2, 0.);
    const auto& nodes = cloud->GetNodes();
    if (nodes.size() != 12)
        throw std::runtime_error("unexpected cloud");
    for (size_t i = 0; i < nodes.size(); ++i) {
        if (i == 0)
            continue;  // the fixed node stays at rest
        double s = static_cast<double>(i);
        nodes[i]->SetPosDt({0.3 * std::sin(1.7 * s), -0.2 * std::cos(1.3 * s), 0.05 * s - 0.25});
    }
    nodes[0]->SetFixed(true);
    // Point collision shapes: proximities create bonds but no contacts act.
    for (auto& n : nodes)
        n->is_boundary = false;
    ChPeridynamics::SetupInitialBonds(&system, cloud);
    // Bond endpoints are ordered by node address, which the liquid's viscous
    // term depends on. Report each node's address rank.
    std::vector<int> rank(nodes.size(), 0);
    for (size_t i = 0; i < nodes.size(); ++i)
        for (size_t j = 0; j < nodes.size(); ++j)
            rank[i] += nodes[j].get() < nodes[i].get();
    for (int step = 1; step <= steps; ++step) {
        system.DoStepDynamics(dt);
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
                << n->volume << ',' << rank[i] << '\n';
        }
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    auto springs = chrono_types::make_shared<ChMatterPeriSprings>();
    springs->k = 2000;
    springs->r = 30;
    run(csv, 0, springs, 1000, 0.002, 12);
    auto poisson = chrono_types::make_shared<ChMatterPeriLinearElastic>();
    poisson->SetYoungModulusPoisson(2e4, 0.3);
    run(csv, 1, poisson, 1000, 0.002, 12);
    auto shear = chrono_types::make_shared<ChMatterPeriLinearElastic>();
    shear->SetYoungModulusShearModulus(2e4, 9e3);
    run(csv, 2, shear, 1000, 0.002, 12);
    auto bb = chrono_types::make_shared<ChMatterPeriBB>();
    bb->SetYoungModulus(3e3);
    bb->damping = 0.01;
    run(csv, 3, bb, 1000, 0.002, 12);
    auto liquid = chrono_types::make_shared<ChMatterPeriLiquid>();
    liquid->density = 1000;
    liquid->viscosity = 0.5;
    liquid->pressure_stiffness = 40;
    run(csv, 4, liquid, 1000, 0.002, 12);
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChMatterPeriLinearElastic,ChMatterPeriLiquid,ChMatterPeriSprings,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=1 "$tmp/reference" "$out/peri-materials.csv"
