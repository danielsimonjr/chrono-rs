#!/usr/bin/env bash
# Usage: bash joint-revolute-translational.sh BUILD OUT
# ChLinkRevoluteTranslational in three scenes: a free slider on a fixed pivot body, two free
# bodies with a rotated frame, and a start far from the constraints (recovery clamp).
# The C++ link reports react_force and react_torque as zero (TODO in
# ChLinkRevoluteTranslational.cpp), so the table holds the four multipliers read through
# IntStateGatherReactions and the loads recovered from the change of momentum.
# Headerless cpp.csv: scene,step,time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then the multipliers[4]; then for each body the
# constraint force[3] in world axes (m dv/dt - m g) and the constraint torque[3] in body axes
# (I dw_local/dt, isotropic inertia). A fixed body reports zero loads.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-revolute-translational.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Scene {
    ChQuaterniond frame;     // csys of the joint
    ChVector3d point;        // csys origin
    double distance;
    bool fixed_first;
    ChVector3d offset1, offset2;  // body centres relative to the pivot and to the slider point
    ChVector3d v1, w1, v2, w2;
    ChVector3d error_pos;   // displacement of body 2 after Initialize
    ChQuaterniond error_rot; // rotation of body 2 after Initialize
};

void run(int scene, const Scene& s) {
    constexpr double dt = 5e-4;
    const ChVector3d g(0, 0, -9.80665);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(g);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);

    const double mass[2] = {3, 1.5}, inertia[2] = {.2, .1};
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    b1->SetFixed(s.fixed_first);
    b1->SetMass(mass[0]);
    b1->SetInertiaXX({inertia[0], inertia[0], inertia[0]});
    b2->SetMass(mass[1]);
    b2->SetInertiaXX({inertia[1], inertia[1], inertia[1]});
    auto x_axis = s.frame.Rotate(VECT_X);
    b1->SetPos(s.point + s.frame.Rotate(s.offset1));
    b1->SetRot(s.frame);
    b2->SetPos(s.point + s.distance * x_axis + s.frame.Rotate(s.offset2));
    b2->SetRot(s.frame);

    auto joint = chrono_types::make_shared<ChLinkRevoluteTranslational>();
    joint->Initialize(b1, b2, ChCoordsys<>(s.point, s.frame), s.distance);
    sys.AddLink(joint);
    // Disturb the start after the link has measured its local frames.
    b2->SetPos(b2->GetPos() + s.error_pos);
    b2->SetRot(s.error_rot * b2->GetRot());
    if (!s.fixed_first) {
        b1->SetPosDt(s.v1);
        b1->SetAngVelParent(s.w1);
    }
    b2->SetPosDt(s.v2);
    b2->SetAngVelParent(s.w2);

    ChPhysicsItem& item = *joint;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 500; ++step) {
        ChVector3d v_old[2] = {b1->GetPosDt(), b2->GetPosDt()};
        ChVector3d w_old[2] = {b1->GetAngVelLocal(), b2->GetAngVelLocal()};
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 10 != 0) continue;
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        std::shared_ptr<ChBody> body[2] = {b1, b2};
        for (auto& b : body) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        ChVectorDynamic<> L(4);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        for (int i = 0; i < 4; i++) std::cout << ',' << L(i);
        for (int i = 0; i < 2; i++) {
            if (i == 0 && s.fixed_first) {
                vec(VNULL);
                vec(VNULL);
                continue;
            }
            vec(mass[i] * (body[i]->GetPosDt() - v_old[i]) / dt - mass[i] * g);
            vec(inertia[i] * (body[i]->GetAngVelLocal() - w_old[i]) / dt);
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    // Scene 0: pivot body fixed. Axis Z is -Y, connector X, guide Y is +Z: B slides under gravity.
    run(0, {QuatFromAngleX(CH_PI_2), {0.3, -0.2, 0.5}, 0.5, true, {0, 0, 0}, {0.1, 0.2, -0.05},
            {}, {}, {0.2, 0.0, -1.0}, {0.5, 0.1, 0.0}, {0.01, -0.02, 0.015}, QuatFromAngleX(0.01)});
    // Scene 1: both free, general frame.
    ChVector3d axis(1, 2, 3);
    axis.Normalize();
    run(1, {QuatFromAngleAxis(0.7, axis), {1, 2, 3}, 0.4, false, {0.05, -0.1, 0.2}, {-0.1, 0.15, 0.1},
            {0.3, -0.2, 0.4}, {0.1, 0.0, -0.3}, {0.2, 0.1, 0}, {-0.1, 0.2, 0.3}, {0, 0, 0}, QUNIT});
    // Scene 2: far from the constraints, so the C/dt terms exceed the 0.6 recovery clamp.
    run(2, {QuatFromAngleY(-0.4), {0, 0, 0}, 0.5, true, {0, 0, 0}, {0.2, 0.05, 0.1},
            {}, {0, 0, 0}, {}, {0, 0, 0}, {0.05, -0.04, 0.03}, QuatFromAngleAxis(0.1, ChVector3d(1, 1, 0).GetNormalized())});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
