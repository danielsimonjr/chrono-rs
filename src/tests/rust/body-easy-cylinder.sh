#!/usr/bin/env bash
# bash body-easy-cylinder.sh BUILD OUT
# body-easy-cylinder.csv: ChBodyEasyCylinder bodies (ChBodyEasy.h) along each ChAxis, turned and away from the origin.
# Columns: the axis (0 X, 1 Y, 2 Z), the case, the mass, the diagonal of the inertia in the body axes, the count and the
# distance of the contacts of the first step, then after 16 steps the time and the position, the rotation (WXYZ), the
# velocity and the angular velocity of the body in the world.
# Cases: 0 to 2 a fixed body with a ball beside it on the body axis X, Y or Z, 0.01 m deep; 3 a free body without a
# collision shape.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/body-easy-cylinder.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

struct Report : ChContactContainer::ReportContactCallback {
    int count = 0;
    double distance = 0;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&, double d, double, const ChVector3d&,
                         const ChVector3d&, ChContactable*, ChContactable*, int) override {
        count++;
        distance += d;
        return true;
    }
};

int main() {
    std::cout << std::setprecision(17);
    const double radius = .3, height = 1.25, ball_radius = .25;
    for (int a = 0; a < 3; a++) {
        const ChAxis axis = a == 0 ? ChAxis::X : a == 1 ? ChAxis::Y : ChAxis::Z;
        for (int id = 0; id < 4; id++) {
            const bool contact = id < 3;
            auto material = chrono_types::make_shared<ChContactMaterialNSC>();
            auto body = contact ? std::make_shared<ChBodyEasyCylinder>(axis, radius, height, 1000, material)
                                : std::make_shared<ChBodyEasyCylinder>(axis, radius, height, 1000, false);
            ChSystemNSC sys;
            sys.SetGravitationalAcceleration({.25, -.5, -2.});
            sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            ChFramed pose({1, -.5, .25}, QuatFromAngleY(.375) * QuatFromAngleX(.25));
            body->SetPos(pose.GetPos());
            body->SetRot(pose.GetRot());
            body->SetFixed(contact);
            // After the pose, which keeps the derivative of the quaternion. A fixed body has no speed.
            if (!contact) {
                body->SetPosDt({.5, .25, -.125});
                body->SetAngVelParent({.75, -1.25, .5});
            }
            sys.AddBody(body);
            if (contact) {
                auto ball = std::make_shared<ChBodyEasySphere>(ball_radius, 1000, false, true, material);
                ChVector3d at = VNULL;
                at[id] = (id == a ? height / 2 : radius) + ball_radius - .01;
                ball->SetPos(pose.TransformPointLocalToParent(at));
                sys.AddBody(ball);
            }
            std::cout << a << ',' << id << ',' << body->GetMass();
            auto vec = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
            vec(body->GetInertiaXX());
            auto report = std::make_shared<Report>();
            for (int k = 0; k < 16; k++) {
                if (!sys.DoStepDynamics(1. / 1024))
                    throw std::runtime_error("integration failed");
                if (k == 0)
                    sys.GetContactContainer()->ReportAllContacts(report);
            }
            std::cout << ',' << report->count << ',' << report->distance << ',' << sys.GetChTime();
            vec(body->GetPos());
            auto q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/body-easy-cylinder.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-easy-cylinder"
"$out/body-easy-cylinder" > "$out/body-easy-cylinder.csv"
