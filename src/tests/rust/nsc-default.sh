#!/usr/bin/env bash
# Usage: bash nsc-default.sh BUILD OUT
# ChSystemNSC with default contact materials (ChContactMaterialNSC without setters), the default recovery
# clamp of 0.6 m/s and Bullet detection without envelope or margin. The minimum bounce speed is set to the
# documented 0.15 m/s because ChContactContainerNSC leaves it uninitialized.
# Scenes: three spheres stacked on a fixed box with initial overlaps above and below the clamp (stack), a
# sphere sliding at 2 m/s until it rolls (slide) and a sphere
# dropped at 2 m/s on the floor along gravity tilted by 0.3 rad (tilt).
# Mode 0 keeps the compiled ChSolverPSOR defaults (50 sweeps, tolerance 0); mode 1 runs PSOR to convergence.
# Columns: mode, scene, step, body, contacts, position (3), rotation (w, x, y, z), velocity (3),
# angular velocity in world axes (3). SI units.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/nsc.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1. / 128.;

struct Count : ChContactContainer::ReportContactCallback {
    int n = 0;
    bool OnReportContact(const V&, const V&, const ChMatrix33<>&, double, double, const V&, const V&,
                         ChContactable*, ChContactable*, int) override {
        ++n;
        return true;
    }
};

void row(int mode, int scene, int step, int id, int contacts, const ChBody& b) {
    const V p = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent();
    const auto& q = b.GetRot();
    std::cout << mode << ',' << scene << ',' << step << ',' << id << ',' << contacts << ',' << p.x() << ','
              << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ','
              << v.x() << ',' << v.y() << ',' << v.z() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
}

void run(int mode, int scene) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    ChCollisionModel::SetDefaultSuggestedMargin(0);
    sys.SetMinBounceSpeed(0.15);
    // The tilt scene turns gravity by 0.3 rad about Y. A rotated box with zero margin loses sphere contacts in
    // Bullet, so the floor stays level and the impact is oblique instead.
    const double s = std::sin(0.3), c = std::cos(0.3);
    sys.SetGravitationalAcceleration(scene == 2 ? V(9.81 * s, 0, -9.81 * c) : V(0, 0, -9.81));
    if (mode == 1) {
        auto solver = sys.GetSolver()->AsIterative();
        solver->SetMaxIterations(20000);
        solver->SetTolerance(1e-14);
    }
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.5));
    floor->EnableCollision(true);
    utils::AddBoxGeometry(floor.get(), material, V(8, 8, 1), VNULL, QUNIT, false);
    sys.AddBody(floor);
    std::vector<std::shared_ptr<ChBody>> bodies;
    auto add = [&](double mass, V inertia, V pos, ChQuaternion<> rot, V vel) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(mass);
        b->SetInertiaXX(inertia);
        b->SetPos(pos);
        b->SetRot(rot);
        b->SetPosDt(vel);
        b->EnableCollision(true);
        sys.AddBody(b);
        bodies.push_back(b);
        return b;
    };
    int steps = 48;
    if (scene == 2)
        steps = 32;
    if (scene == 0) {
        // Overlaps of 1/64 m (2 m/s at this step, above the clamp), 1/512 m and 1/2048 m (below it).
        const double z[3] = {0.5 - 1. / 64, 1.5 - 1. / 64 - 1. / 512, 2.5 - 1. / 64 - 1. / 512 - 1. / 2048};
        for (double zi : z) {
            auto b = add(1, V(0.1, 0.1, 0.1), V(0, 0, zi), QUNIT, VNULL);
            utils::AddSphereGeometry(b.get(), material, 0.5, VNULL, QUNIT, false);
        }
    } else if (scene == 1) {
        // Overlap 1/1024 m, sliding at 2 m/s without spin until friction makes it roll.
        auto b = add(2, V(0.2, 0.2, 0.2), V(0, 0, 0.5 - 1. / 1024), QUNIT, V(2, 0, 0));
        utils::AddSphereGeometry(b.get(), material, 0.5, VNULL, QUNIT, false);
        steps = 64;
    } else {
        // A sphere 1/256 m above the floor falls at 2 m/s along the tilted gravity.
        auto b = add(1, V(0.1, 0.1, 0.1), V(0, 0, 0.5 + 1. / 256), QUNIT, V(2 * s, 0, -2 * c));
        utils::AddSphereGeometry(b.get(), material, 0.5, VNULL, QUNIT, false);
    }
    for (int step = 0; step < steps; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        auto count = chrono_types::make_shared<Count>();
        sys.GetContactContainer()->ReportAllContacts(count);
        for (size_t i = 0; i < bodies.size(); ++i)
            row(mode, scene, step, int(i), count->n, *bodies[i]);
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int mode = 0; mode < 2; ++mode)
        for (int scene = 0; scene < 3; ++scene)
            run(mode, scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/nsc.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/nsc"
"$tmp/nsc" > "$out/nsc-default.csv"
