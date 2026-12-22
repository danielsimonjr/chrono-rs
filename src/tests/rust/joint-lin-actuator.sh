#!/usr/bin/env bash
# Usage: bash joint-lin-actuator.sh BUILD OUT
# ChLinkLockLinActuator in three scenes: a ramp on a fixed marker 2, a sine between two
# free rotated bodies, and a constant start 0.1 m off the rod length, aimed along +Y,
# so that C/dt exceeds the 0.6 recovery clamp and marker 2 aims along its own Y axis.
# Headerless cpp.csv: scene,step,time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then the multiplier L (IntStateGatherReactions);
# GetReaction2 force[3] and torque[3] in marker 2 axes; then for each body the constraint
# force[3] in world axes (m dv/dt - m g) and the constraint torque[3] in body axes
# (I dw_local/dt, isotropic inertia). A fixed body reports zero loads.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-lin-actuator.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Scene {
    std::shared_ptr<ChFunction> law;
    double offset;
    ChQuaterniond q1, q2;
    ChVector3d x2, p2_local, p1_local, dir;
    double distance;
    bool fixed_second;
    ChVector3d v1, w1, v2, w2;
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

    const double mass[2] = {2, 1}, inertia[2] = {.15, .08};
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    b2->SetFixed(s.fixed_second);
    for (int i = 0; i < 2; i++) {
        auto b = i == 0 ? b1 : b2;
        b->SetMass(mass[i]);
        b->SetInertiaXX({inertia[i], inertia[i], inertia[i]});
    }
    ChVector3d q_point = s.x2 + s.q2.Rotate(s.p2_local);
    ChVector3d p_point = q_point + s.distance * s.dir;
    b2->SetPos(s.x2);
    b2->SetRot(s.q2);
    b1->SetPos(p_point - s.q1.Rotate(s.p1_local));
    b1->SetRot(s.q1);
    b1->SetPosDt(s.v1);
    b1->SetAngVelParent(s.w1);
    if (!s.fixed_second) {
        b2->SetPosDt(s.v2);
        b2->SetAngVelParent(s.w2);
    }

    auto joint = chrono_types::make_shared<ChLinkLockLinActuator>();
    joint->Initialize(b1, b2, false, ChFramed(p_point), ChFramed(q_point));
    joint->SetActuatorFunction(s.law);
    joint->SetDistanceOffset(s.offset);
    sys.AddLink(joint);

    ChPhysicsItem& item = *joint;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 400; ++step) {
        ChVector3d v_old[2] = {b1->GetPosDt(), b2->GetPosDt()};
        ChVector3d w_old[2] = {b1->GetAngVelLocal(), b2->GetAngVelLocal()};
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 8 != 0) continue;
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        std::shared_ptr<ChBody> body[2] = {b1, b2};
        for (auto& b : body) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        ChVectorDynamic<> L(1);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        std::cout << ',' << L(0);
        auto reaction = joint->GetReaction2();
        vec(reaction.force);
        vec(reaction.torque);
        for (int i = 0; i < 2; i++) {
            if (i == 1 && s.fixed_second) {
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
    ChVector3d a1(1, 2, 3);
    a1.Normalize();
    run(0, {chrono_types::make_shared<ChFunctionRamp>(0, 0.4), 1.0, QuatFromAngleAxis(0.7, a1), QUNIT,
            {0.2, -0.1, 0.3}, {0.05, 0.02, -0.03}, {0, 0.1, 0.05}, ChVector3d(1, 0.3, -0.5).GetNormalized(), 1.0, true,
            {0.1, 0, 0}, {0.2, -0.1, 0.3}, {}, {}});
    run(1, {chrono_types::make_shared<ChFunctionSine>(0.1, 2.0, 0.3, 0.05), 0.8, QuatFromAngleY(0.4),
            QuatFromAngleAxis(-0.3, ChVector3d(1, 1, 0).GetNormalized()), {-0.5, 0.4, 1.0}, {0.1, -0.05, 0.02},
            {-0.08, 0.03, 0.12}, ChVector3d(0.5, -1, 0.2).GetNormalized(), 0.88, false,
            {0.2, 0.1, 0}, {0.3, 0, -0.2}, {-0.1, 0, 0.2}, {0, 0.4, 0.1}});
    run(2, {chrono_types::make_shared<ChFunctionConst>(0.3), 0.5, QuatFromAngleX(0.2), QUNIT, {0, 0, 0}, {0, 0, 0},
            {0.02, -0.05, 0.03}, {0, 1, 0}, 0.9, true, {}, {0, 0, 0.5}, {}, {}});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
