#!/usr/bin/env bash
# bash mesh-group.sh BUILD OUT (Chrono_core shared build, default float Bullet)
# Cases 0..3: ricochet, three-mass transfer, simultaneous arrival, and a
# masked nearer plate. ID order varies over permutations of roles A,B,C.
# The initial gap of 1/2 m closes at 8 m/s on every first eligible strike.
# Advance NSC by 1/16 s, then by 1/2048 s for all subsequent interactions.
# Rows: case, three role numbers in registration order, duration, steps,
# impulse count, three states in ID order (position, quaternion wxyz, linear
# and angular world velocity), then for each loaded pair: IDs a<b, time at
# the start of the substep, world impulse xyz on b. Units kg, m, s.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ $(setting CH_USE_BULLET_DOUBLE) != OFF ]]; then
    echo 'Use a build with CH_USE_BULLET_DOUBLE=OFF' >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-group.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

using namespace chrono;

void xyz(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

using Bodies = std::array<std::shared_ptr<ChBody>, 3>;
struct Recorder : ChContactContainer::ReportContactCallback {
    Bodies bodies;
    std::array<std::array<ChVector3d, 3>, 3> forces = {};
    int id(ChContactable* c) const {
        for (int i = 0; i < 3; ++i)
            if (bodies[i].get() == c)
                return i;
        throw std::runtime_error("Unknown body");
    }
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>& plane,
                         double, double, const ChVector3d& force, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        int a = id(first), b = id(second);
        if (a < b)
            forces[a][b] += plane * force;
        else
            forces[b][a] -= plane * force;
        return true;
    }
};

struct Sample {
    int a, b;
    double time;
    ChVector3d impulse;
};

void run(int mode, const std::array<int,3>& order) {
    constexpr double sweep = 1. / 16;
    ChSystemNSC sys;
    sys.SetMaxPenetrationRecoverySpeed(0);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(1.f);
    Bodies bodies;
    for (int i = 0; i < 3; ++i) {
        const int role = order[i];
        auto body = bodies[i] = std::make_shared<ChBody>();
        body->SetMass(2);
        body->SetInertiaXX({2, 2, 2});
        body->SetFixed((mode == 0 || mode == 3) && role != 1);
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        auto triangle = [&](ChVector3d a, ChVector3d b, ChVector3d c) {
            auto& v = mesh->GetCoordsVertices();
            int j = int(v.size());
            v.insert(v.end(), {a, b, c});
            mesh->GetIndicesVertices().push_back({j, j+1, j+2});
        };
        auto floor = [&](double z) { triangle({-2,-2,z}, {2,-2,z}, {0,2,z}); };
        auto tip = [&]() { triangle({0,0,-.125}, {-.25,.25,0}, {.25,.25,0}); };
        if (role == 0) {
            floor(0);
            body->SetPos({0,0,-.75});
            if (!body->IsFixed()) body->SetPosDt({0,0,8});
        } else if (role == 1) {
            tip();
            if (mode == 1)
                floor(.125);
            else
                triangle({0,0,.125}, {-.25,-.25,0}, {.25,-.25,0});
            if (mode == 0 || mode == 3) body->SetPosDt({0,0,-8});
        } else if (mode == 1) {
            tip();
            body->SetPos({0,0,.875});
        } else if (mode == 3) {
            floor(0);
            body->SetPos({0,0,-.5});
        } else {
            triangle({2,-2,0}, {-2,-2,0}, {0,2,0});
            body->SetPos({0,0,.75});
            if (mode == 2) body->SetPosDt({0,0,-8});
        }
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, false, false, sweep));
        body->GetCollisionModel()->SetEnvelope(0);
        if (mode == 3 && role == 2) body->GetCollisionModel()->SetFamily(1);
        if (mode == 3 && role == 1) body->GetCollisionModel()->DisallowCollisionsWith(1);
        body->EnableCollision(true);
        sys.AddBody(body);
    }
    const double duration = mode == 0 ? .375 : .25;
    std::vector<Sample> samples;
    int steps = 0;
    while (sys.GetChTime() < duration) {
        const double time = sys.GetChTime();
        const double dt = steps++ ? 1./2048 : 1./16;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Dynamics step failed");
        auto report = std::make_shared<Recorder>();
        report->bodies = bodies;
        sys.GetContactContainer()->ReportAllContacts(report);
        for (int a = 0; a < 3; ++a)
            for (int b = a+1; b < 3; ++b) {
                auto j = report->forces[a][b] * dt;
                if (j.Length() > 0)
                    samples.push_back({a,b,time,j});
            }
    }
    const size_t expected[] = {3,2,2,1};
    if (samples.size() != expected[mode] || samples[0].time != 1./16 + 1./2048 ||
        (mode == 2 && samples[0].time != samples[1].time))
        throw std::runtime_error("Unexpected NSC contact timeline");
    for (const auto& sample : samples) {
        double expected_j = mode == 1 ? 16 : 32;
        if (std::abs(std::abs(sample.impulse.z()) - expected_j) > 1e-8)
            throw std::runtime_error("Unexpected transfer impulse");
    }
    std::cout << mode;
    for (int id : order) std::cout << ',' << id;
    std::cout << ',' << duration << ',' << steps << ',' << samples.size();
    for (auto& body : bodies) {
        xyz(body->GetPos());
        auto q = body->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(body->GetPosDt());
        xyz(body->GetAngVelParent());
    }
    for (const auto& sample : samples) {
        std::cout << ',' << sample.a << ',' << sample.b << ',' << sample.time;
        xyz(sample.impulse);
    }
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int mode = 0; mode < 4; ++mode) {
        std::array<int,3> order = {0,1,2};
        do {
            run(mode, order);
        } while (std::next_permutation(order.begin(),order.end()));
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/mesh-group.csv"
