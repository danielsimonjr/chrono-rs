#!/usr/bin/env bash
# Usage: bash robot-gravity.sh BUILD OUT (shared Chrono_core)
# cpp.csv: case, step, q[4], total mass, body masses[5], COM poses[5],
# marker poses[5], FK tool pose, center of mass, potential, dV/dq[4].
# Each pose is xyz, wxyz. The generalized effort comes from finite
# differences of gravity potential, not from GetMotorsForce.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/robot-gravity.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
// Compile the original industrial model sources against a core-only build.
#include "chrono_models/robot/industrial/IndustrialRobot.cpp"
#include "chrono_models/robot/industrial/IndustrialRobotSCARA.cpp"
#include "chrono_models/robot/industrial/IndustrialKinematics.cpp"
#include "chrono_models/robot/industrial/IndustrialKinematicsSCARA.cpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using namespace chrono::industrial;

void scalar(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("invalid SCARA state");
    std::cout << ',' << x;
}
void vector3(ChVector3d p) {
    scalar(p.x()); scalar(p.y()); scalar(p.z());
}
void pose(const ChCoordsysd& c) {
    vector3(c.pos);
    scalar(c.rot.e0()); scalar(c.rot.e1()); scalar(c.rot.e2()); scalar(c.rot.e3());
}

void run(int id) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    ChFramed base;
    std::array<double,5> lengths = {.5, .375, .25, .125, .0625};
    sys.SetGravitationalAcceleration({0., -9.81, 0.});
    if (id == 1) {
        ChQuaterniond tilt(2., 1., -2., 4.);
        tilt.Normalize();
        base = ChFramed({.25, -.125, .5}, tilt);
        sys.SetGravitationalAcceleration({1., -8., -2.5});
    }
    if (id == 2) {
        base = ChFramed({-.25, .5, -.125}, Q_ROTATE_Y_TO_Z);
        lengths = {.25, .625, .375, .1875, .125};
        sys.SetGravitationalAcceleration({-4., 1.5, -8.});
    }
    IndustrialRobotSCARA robot(&sys, lengths, base);
    auto bodies = robot.GetBodies();
    auto markers = robot.GetMarkers();
    if (id != 0) {
        const double mass[] = {2.5, 1.75, 2.25, .5, .625};
        for (int i = 0; i < 5; ++i) bodies[i]->SetMass(mass[i]);
    }
    std::array<ChCoordsysd,5> start, rest;
    for (int i = 0; i < 5; ++i) {
        bodies[i]->Update(0, UpdateFlags::UPDATE_ALL);
        start[i] = bodies[i]->GetCoordsys();
        rest[i] = markers[i]->GetAbsCoordsys();
    }

    // The physical model has a ground marker. The FK helper starts at
    // the shoulder instead and also needs a frame below the screw.
    ChCoordsysd screw = rest[3] * ChCoordsysd({0, 0, -lengths[3]}, QUNIT);
    IndustrialKinematicsSCARA fk({rest[1], rest[2], rest[3], screw, rest[4]}, lengths);

    // Prescribe a pose by rotating downstream C++ bodies about the original
    // marker axes, then translating the screw and tool along the wrist Z.
    // No constraints are modified and no dynamics step is performed.
    auto potential = [&](const ChVectorDynamic<>& u) {
        ChFramed transform;
        double energy = 0;
        for (int i = 0; i < 5; ++i) {
            if (i >= 1 && i <= 3) {
                ChFramed axis(rest[i]);
                ChFramed delta({0, 0, i == 3 ? u[3] : 0.}, QuatFromAngleZ(u[i-1]));
                transform = transform * (axis * delta * axis.GetInverse());
            }
            bodies[i]->SetCoordsys(transform * start[i]);
            bodies[i]->Update(0, UpdateFlags::UPDATE_ALL);
            energy -= bodies[i]->GetMass() * Vdot(sys.GetGravitationalAcceleration(), bodies[i]->GetPos());
        }
        return energy;
    };

    for (int step = 0; step < 13; ++step) {
        ChVectorDynamic<> u(4);
        double t = (step - 6.) / 6.;
        u << 1.25*t, -2.*t*t, 2.5*t, .125*t;
        if (step == 0) u << 0., 0., 0., 0.;
        if (step == 1) u << .75, 0., 0., 0.;
        if (step == 2) u << 0., -.625, 0., 0.;
        if (step == 3) u << 0., 0., -1.5, 0.;
        if (step == 4) u << 0., 0., 0., -.125;
        if (step == 6) u << -1.5, 1.25, -.75, .1875;
        double effort[4];
        for (int i = 0; i < 4; ++i) {
            const double h = 1. / 1024.;
            auto at = [&](double k) {
                auto v = u;
                v[i] += k*h;
                return potential(v);
            };
            double m2 = at(-2), m1 = at(-1), p1 = at(1), p2 = at(2);
            effort[i] = (8*(p1-m1) - (p2-m2)) / (12*h);
        }
        double energy = potential(u);
        auto tcp = fk.GetFK(u);
        auto actual = robot.GetMarkerTCP()->GetAbsCoordsys();
        if ((tcp.pos - actual.pos).Length() > 1e-12 || (tcp.rot - actual.rot).Length() > 1e-12)
            throw std::runtime_error("TCP and FK differ");

        std::cout << id << ',' << step;
        for (int i = 0; i < 4; ++i) scalar(u[i]);
        scalar(robot.GetMass());
        ChVector3d moment(0., 0., 0.);
        for (auto& body : bodies) {
            scalar(body->GetMass());
            moment += body->GetPos() * body->GetMass();
        }
        for (auto& body : bodies) pose(body->GetCoordsys());
        for (auto& marker : markers) pose(marker->GetAbsCoordsys());
        pose(tcp);
        vector3(moment / robot.GetMass());
        scalar(energy);
        for (auto f : effort) scalar(f);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 3; ++i) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
