#!/usr/bin/env bash
# bash core-body-inertia.sh BUILD OUT. The inertia tensor of a ChBody and ChBody::ForceToRest. SI units, no header, 17
# significant digits, 36 columns, unused ones 0.
# Record 0, one row for each case: 0, case, GetInertiaXX (3), GetInertiaXY (3), GetInvInertia (rows, 9),
#   ComputeQInertia (rows, 16), 3 unused. The body has the rotation of 0.7 rad about (1, 2, 3). Cases:
#   0 SetInertiaXX(1, 2, 3); 1 SetInertiaXX(0.05, 0.08, 0.06) and SetInertiaXY(0.01, -0.02, 0.005); 2 the tensor of
#   case 1 through SetInertia; 3 case 1 with a later SetInertiaXX(0.07, 0.09, 0.1), which keeps the products.
# Record 1, one row for each step and body: 1, step, body, position (3), quaternion (w x y z), velocity (3), angular
#   velocity in world axes (3), acceleration (3), angular acceleration in world axes (3), 14 unused. A ChSystemNSC
#   with Bullet detection, gravity (0, 0, -9.81), minimum bounce speed 0.15 m/s, steps of 2e-3 s and a fixed floor
#   (box 8 x 4 x 0.2 m, centre at (2, 0, -0.1)). Bodies of 1.5 kg with the tensor of case 1, all turned by 0.4 rad about
#   (1, 1, 0) and spinning at (1, -2, 3) rad/s in world axes: 0 no shape, 1 sphere (radius 0.1), 2 box (0.2, 0.25,
#   0.3), 3 capsule (radius 0.1, height 0.2), 4 cylinder (radius 0.1, height 0.2), at x = id and z = 0.3, 0.12, 0.21,
#   0.2 and 0.14 m. 80 steps, with ForceToRest for each body before step 61.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-body-inertia.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

using namespace chrono;

void row(std::vector<double> values) {
    values.resize(36, 0.0);
    for (size_t i = 0; i < values.size(); ++i)
        std::cout << (i ? "," : "") << values[i];
    std::cout << '\n';
}

void add(std::vector<double>& out, const ChVector3d& v) {
    out.insert(out.end(), {v.x(), v.y(), v.z()});
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d diagonal(0.05, 0.08, 0.06), products(0.01, -0.02, 0.005);
    for (int id = 0; id < 4; ++id) {
        ChBody body;
        body.SetRot(QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));
        if (id == 0) {
            body.SetInertiaXX({1, 2, 3});
        } else if (id == 2) {
            ChMatrix33<> tensor;
            tensor << 0.05, 0.01, -0.02, 0.01, 0.08, 0.005, -0.02, 0.005, 0.06;
            body.SetInertia(tensor);
        } else {
            body.SetInertiaXX(diagonal);
            body.SetInertiaXY(products);
            if (id == 3)
                body.SetInertiaXX({0.07, 0.09, 0.1});
        }
        std::vector<double> out = {0, double(id)};
        add(out, body.GetInertiaXX());
        add(out, body.GetInertiaXY());
        const auto& inverse = body.GetInvInertia();
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                out.push_back(inverse(i, j));
        ChMatrix44<> q;
        body.ComputeQInertia(q);
        for (int i = 0; i < 4; ++i)
            for (int j = 0; j < 4; ++j)
                out.push_back(q(i, j));
        row(out);
    }
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetMinBounceSpeed(0.15);
    sys.SetGravitationalAcceleration({0, 0, -9.81});
    auto material = chrono_types::make_shared<ChContactMaterialNSC>();
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos({2, 0, -0.1});
    floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 8, 4, 0.2));
    floor->EnableCollision(true);
    sys.AddBody(floor);
    std::shared_ptr<ChCollisionShape> shapes[5] = {
        nullptr, chrono_types::make_shared<ChCollisionShapeSphere>(material, 0.1),
        chrono_types::make_shared<ChCollisionShapeBox>(material, 0.2, 0.25, 0.3),
        chrono_types::make_shared<ChCollisionShapeCapsule>(material, 0.1, 0.2),
        chrono_types::make_shared<ChCollisionShapeCylinder>(material, 0.1, 0.2)};
    const double heights[5] = {0.3, 0.12, 0.21, 0.2, 0.14};
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 5; ++i) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(1.5);
        body->SetInertiaXX(diagonal);
        body->SetInertiaXY(products);
        body->SetPos({double(i), 0, heights[i]});
        body->SetRot(QuatFromAngleAxis(0.4, ChVector3d(1, 1, 0).GetNormalized()));
        body->SetAngVelParent({1, -2, 3});
        if (shapes[i])
            body->AddCollisionShape(shapes[i]);
        body->EnableCollision(true);
        sys.AddBody(body);
        bodies.push_back(body);
    }
    for (int step = 1; step <= 80; ++step) {
        if (step == 61)
            for (auto& body : bodies)
                body->ForceToRest();
        if (!sys.DoStepDynamics(2e-3))
            throw std::runtime_error("Step failed");
        for (int i = 0; i < 5; ++i) {
            const auto& b = bodies[i];
            std::vector<double> out = {1, double(step), double(i)};
            add(out, b->GetPos());
            const auto q = b->GetRot();
            out.insert(out.end(), {q.e0(), q.e1(), q.e2(), q.e3()});
            add(out, b->GetPosDt());
            add(out, b->GetAngVelParent());
            add(out, b->GetPosDt2());
            add(out, b->GetAngAccParent());
            row(out);
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -o "$tmp/reference"
"$tmp/reference" > "$out/core-body-inertia.csv"
