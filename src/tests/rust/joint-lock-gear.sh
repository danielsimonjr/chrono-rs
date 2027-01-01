#!/usr/bin/env bash
# Usage: bash joint-lock-gear.sh BUILD OUT [--prime]
# ChLinkLockGear between two bodies, each on a ChLinkLockRevolute to a fixed truss, with a PSOR solver of 2000
# sweeps and tolerance zero. Start directly with DoStepDynamics to exercise the first physics update.
# Use --prime only with historical libraries which need an explicit visual update before the first step.
# A torque about the shaft of body 1 changes sign at step 41, so the loaded flank and the pressure angle flip.
# Scenes: 0 external spur gears with an axial shaft offset that the link moves away; 1 internal (epicyclic) gear with
# pressure and helix angles and the phase set automatically; 2 bevel gears with crossed shafts pointing away from the
# apex (shaft 1 moves once onto the sphere); 3 spur gears with a fixed phase enforced from a misaligned start; 4 bevel
# gears with both shafts pointing toward the apex, where the radii are negative and the shift moves shaft 1 back and
# forth at every step; 5 internal bevel gears with an enforced phase whose error starts above pi (wrapped, then clamped
# to -45 degrees); 6 spur gears whose rotation 1 starts just below +pi and crosses it; 7 spur gears with an enforced
# phase whose error starts above 45 degrees (clamped); 8 bevel gears whose shafts meet at 18.3 degrees (cosine 0.949,
# below the 0.96 that separates bevel from spur gears); 9 spur gears with shafts at 13.8 degrees (cosine 0.971);
# 10 spur gears with an enforced phase whose error starts below -pi: the update wraps to +0.5 rad before limiting the correction.
# Headerless cpp.csv, one row per step: scene, step, time, a1, a2, r1, r2, marker 1 position[3], marker 2 position[3],
# marker 2 rotation[wxyz], shaft 1 position in body 1[3], then for body 1 and body 2: rotation[wxyz] and world
# angular velocity[3]; then the multiplier of the gear row.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ $# == 3 && $3 != --prime ]]; then
    echo "Expected BUILD OUT [--prime]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-lock-gear.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Scene {
    ChVector3d x2;               // position of body 2 (body 1 sits at the origin)
    ChQuaterniond shaft_rot2;    // shaft 2 rotation in body 2 axes (Z is the shaft)
    ChVector3d shaft1;           // shaft 1 position in body 1 axes
    double tau, alpha, beta;
    bool epicyclic, phase, automatic;
    double phase_value, w1;
};

void run(int scene, const Scene& s, bool prime) {
    constexpr double dt = 1e-3;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetFixed(true);
    sys.AddBody(truss);
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    b1->SetMass(2);
    b1->SetInertiaXX({0.2, 0.2, 0.3});
    b2->SetMass(1);
    b2->SetInertiaXX({0.1, 0.1, 0.15});
    b2->SetPos(s.x2);
    b1->SetAngVelParent({0, 0, s.w1});
    const unsigned int acc = b1->AddAccumulator();
    auto hinge1 = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge1->Initialize(b1, truss, ChFramed(VNULL));
    sys.AddLink(hinge1);
    auto hinge2 = chrono_types::make_shared<ChLinkLockRevolute>();
    hinge2->Initialize(b2, truss, ChFramed(s.x2, s.shaft_rot2));
    sys.AddLink(hinge2);
    auto gear = chrono_types::make_shared<ChLinkLockGear>();
    gear->Initialize(b1, b2, ChFramed());
    gear->SetFrameShaft1(ChFramed(s.shaft1));
    gear->SetFrameShaft2(ChFramed(VNULL, s.shaft_rot2));
    gear->SetTransmissionRatio(s.tau);
    gear->SetPressureAngle(s.alpha);
    gear->SetPitchAngle(s.beta);
    gear->SetEpicyclic(s.epicyclic);
    gear->SetEnforcePhase(s.phase);
    gear->SetPhase(s.phase_value);
    if (s.automatic)
        gear->SetPhaseAutomatically();
    sys.AddLink(gear);
    if (prime)
        sys.Update();
    ChPhysicsItem& item = *gear;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 80; ++step) {
        b1->EmptyAccumulator(acc);
        b1->AccumulateTorque(acc, ChVector3d(0, 0, step <= 40 ? 2.0 : -3.0), false);
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("integration failed");
        ChVectorDynamic<> L(1);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << gear->GetRotation1() << ','
                  << gear->GetRotation2() << ',' << gear->GetRadius1() << ',' << gear->GetRadius2();
        vec(gear->GetMarker1()->GetAbsCoordsys().pos);
        vec(gear->GetMarker2()->GetAbsCoordsys().pos);
        quat(gear->GetMarker2()->GetAbsCoordsys().rot);
        vec(gear->GetFrameShaft1().GetPos());
        for (auto& b : {b1, b2}) {
            quat(b->GetRot());
            vec(b->GetAngVelParent());
        }
        std::cout << ',' << L(0) << '\n';
    }
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    const ChQuaterniond id = QUNIT;
    const Scene scenes[11] = {
        {{0.6, 0, 0}, id, {0, 0, 0.05}, 0.5, 0.35, 0, false, false, false, 0, 1.0},
        {{0.3, 0.1, 0}, id, {0, 0, 0}, 0.25, 0.3, 0.2, true, true, true, 0, -0.5},
        {{0.4, 0, -0.4}, QuatFromAngleY(CH_PI_2), {0, 0, 0}, 0.8, 0.2, 0, false, false, false, 0, 0.3},
        {{0, 0.5, 0}, id, {0, 0, 0}, 1.5, 0, 0, false, true, false, 0.2, 0.0},
        {{0.4, 0, 0.4}, QuatFromAngleY(-CH_PI_2), {0, 0, 0}, 0.8, 0.2, 0, false, false, false, 0, 0.3},
        {{0.4, 0, -0.4}, QuatFromAngleY(CH_PI / 3), {0, 0, 0}, 2.5, 0.2, 0.1, true, true, false, -(CH_2PI - 0.3), 0.3},
        {{-0.6, 0.01, 0}, id, {0, 0, 0}, 1.0, 0.25, 0, false, false, false, 0, -3.0},
        {{0.6, 0, 0}, id, {0, 0, 0}, 1.0, 0.25, 0, false, true, false, -1.2, 0.0},
        {{0.5, 0, -0.1}, QuatFromAngleY(0.32), {0, 0, 0}, 0.8, 0.2, 0, false, false, false, 0, 0.3},
        {{0.5, 0, 0}, QuatFromAngleY(0.24), {0, 0, 0}, 0.8, 0.2, 0, false, false, false, 0, 0.3},
        {{0.6, 0, 0}, id, {0, 0, 0}, 1.0, 0.25, 0, false, true, false, CH_2PI - 0.5, 0.0}};
    for (int i = 0; i < 11; i++)
        run(i, scenes[i], argc > 1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${@:3}" > "$out/cpp.csv"
