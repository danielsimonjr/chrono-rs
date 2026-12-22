#!/usr/bin/env bash
# Usage: bash joint-marker-lines.sh BUILD OUT
# ChLinkLockTrajectory (scenes 0-2: ramp with a start error, sine with a free body 2, wrapped
# ramp) and ChLinkLockPointSpline (scenes 3-5: a fixed sloped line, two free bodies, a start
# beyond the end of the segment) on ChLineSegment lines.
# Headerless cpp.csv: scene,step,time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then the multipliers (3 rows for the trajectory,
# 2 for the spline) read through IntStateGatherReactions; then for each body the constraint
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-marker-lines.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/physics/ChLinkLockPointSpline.h"
#include "chrono/physics/ChLinkLockTrajectory.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Scene {
    bool spline;
    std::shared_ptr<ChFunction> law;
    bool modulo;
    ChVector3d line_a, line_b;
    double s0;                // line parameter at t = 0 (trajectory)
    ChQuaterniond q1, q2;
    ChVector3d x2, local1, point_offset;  // point_offset: spline marker 1 in B axes
    ChVector3d error;         // displacement of body 1 after the link is built
    bool fixed_second;
    ChVector3d v1, w1, v2, w2;
    double tolerance;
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
    b2->SetPos(s.x2);
    b2->SetRot(s.q2);
    ChVector3d p_world;
    if (s.spline)
        p_world = s.x2 + s.q2.Rotate(s.point_offset);
    else
        p_world = s.x2 + s.q2.Rotate(s.line_a * (1 - s.s0) + s.line_b * s.s0);
    b1->SetRot(s.q1);
    b1->SetPos(p_world - s.q1.Rotate(s.local1));
    b1->SetPosDt(s.v1);
    b1->SetAngVelParent(s.w1);
    if (!s.fixed_second) {
        b2->SetPosDt(s.v2);
        b2->SetAngVelParent(s.w2);
    }

    auto line = chrono_types::make_shared<ChLineSegment>(s.line_a, s.line_b);
    std::shared_ptr<ChLink> joint;
    if (s.spline) {
        auto j = chrono_types::make_shared<ChLinkLockPointSpline>();
        j->Initialize(b1, b2, ChFramed(p_world));
        j->SetTrajectory(line);
        j->SetTolerance(s.tolerance);
        joint = j;
    } else {
        auto j = chrono_types::make_shared<ChLinkLockTrajectory>();
        j->Initialize(b1, b2, s.local1, line);
        j->SetTimeLaw(s.law);
        j->WrapTimeLaw(s.modulo);
        joint = j;
    }
    sys.AddLink(joint);
    b1->SetPos(b1->GetPos() + s.error);

    const int rows = s.spline ? 2 : 3;
    ChPhysicsItem& item = *joint;
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 300; ++step) {
        ChVector3d v_old[2] = {b1->GetPosDt(), b2->GetPosDt()};
        ChVector3d w_old[2] = {b1->GetAngVelLocal(), b2->GetAngVelLocal()};
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 6 != 0) continue;
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        std::shared_ptr<ChBody> body[2] = {b1, b2};
        for (auto& b : body) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        ChVectorDynamic<> L(rows);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        for (int i = 0; i < rows; i++) std::cout << ',' << L(i);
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
    auto n = [](double x, double y, double z) { return ChVector3d(x, y, z).GetNormalized(); };
    const ChQuaterniond id = QUNIT;
    // Trajectory
    run(0, {false, chrono_types::make_shared<ChFunctionRamp>(0.1, 0.8), false, {0.1, 0.2, 0.3}, {1.1, 0.4, -0.2}, 0.1,
            QuatFromAngleY(0.5), QuatFromAngleAxis(0.7, n(1, 2, 3)), {0.3, -0.2, 0.5}, {0.05, -0.02, 0.1}, {},
            {0.002, -0.001, 0.0015}, true, {0.1, 0, 0.05}, {0.2, 0, 0.1}, {}, {}, 0});
    run(1, {false, chrono_types::make_shared<ChFunctionSine>(0.4, 1.5, 0.2, 0.5), false, {0, 0, 0}, {0.6, 0.6, 0.3},
            0.4 * std::sin(0.2) + 0.5, id, QuatFromAngleX(-0.4), {-0.2, 0.1, 0.8}, {0, 0.1, 0}, {}, {}, false, {}, {},
            {}, {0.1, 0.2, 0}, 0});
    run(2, {false, chrono_types::make_shared<ChFunctionRamp>(0.9, 2.0), true, {0, 0, 0}, {0.5, 0, 0.5}, 0.9, id,
            QuatFromAngleZ(0.3), {0, 0, 0}, {0, 0, 0.05}, {}, {}, true, {}, {}, {}, {}, 0});
    // Point on spline
    run(3, {true, nullptr, false, {-0.5, 0, 0}, {0.5, 0, 0}, 0, QuatFromAngleAxis(0.4, n(0, 0, 1)),
            QuatFromAngleY(-0.35), {0, 0, 0}, {0.03, 0.02, -0.01}, {0.1, 0.01, -0.02}, {}, true, {0.2, 0, 0.1}, {}, {},
            {}, 1e-6});
    run(4, {true, nullptr, false, {-1, 0.5, 0}, {1, 0.5, 0.4}, 0, QuatFromAngleAxis(-0.3, n(1, 0, 0)),
            QuatFromAngleAxis(0.3, n(1, 1, 0)), {0.2, -0.1, 0.3}, {-0.02, 0.04, 0.03}, {0.2, 0.55, 0.1}, {}, false,
            {0, 0.1, 0}, {0.1, 0.2, 0.3}, {0.05, 0, 0}, {0, 0.1, 0}, 1e-6});
    run(5, {true, nullptr, false, {-0.5, 0, 0}, {0.5, 0, 0}, 0, id, id, {0, 0, 0}, {0, 0, 0}, {0.7, 0.02, 0}, {}, true,
            {}, {}, {}, {}, 1e-3});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
