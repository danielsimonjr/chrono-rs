#!/usr/bin/env bash
# Usage: bash joint-weld-turning.sh BUILD OUT
# A weld or a ball joint between body 1 and body 2, where body 2 (which carries frame 2) turns, so the residual expressed in frame 2
# gains the term -omega_2 x C. The weld is ChLinkMateFix (scenes 0 and 2) or ChLinkLockLock (scenes 1 and 3), set up
# at one world point; then body 1 is moved by under 0.6 mm and turned by under 1 mrad so that the residual is not zero
# and stays below the recovery clamp of 0.6 m/s at a step of 1 ms. Linearized implicit Euler, PSOR solver with 2000
# sweeps and tolerance zero. Scenes 0 and 1: body 2 on a ChLinkLockRevolute about world Z to a fixed truss, spinning
# at 3 rad/s under gravity -Y. Scenes 2 and 3: both bodies tumble free in zero gravity, rotated at the start, with a
# rigid initial velocity field. Scenes 4 and 5 repeat scenes 0 and 2 with a ball joint in place of the weld:
# ChLinkLockSpherical on the spinning body and ChLinkMateSpherical on the tumbling one, whose point rows are the same.
# Scenes 6, 7 and 8 repeat the tumbling scene with ChLinkLockLock, ChLinkMateFix and ChLinkLockSpherical and with ten
# times the offset of body 1 (4 mm and 9 mrad), so that each residual row exceeds the recovery clamp of 0.6 per second
# and is clamped one row at a time. The joint frame has world axes and body 2 is turned by 0.3 rad about X, so the axes
# of marker 2 differ from the axes of body 2, and the clamp makes the result depend on which axes the rows use.
# Body 1 is the second body of the scene (index 1), body 2 the third (index 2).
# Headerless cpp.csv, one row per step: scene, step, time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then GetReaction1 and GetReaction2 of the weld or ball joint in world axes:
# force[3] and torque[3] on body 1 about the origin of frame 1, force[3] and torque[3] on body 2 about the origin of
# frame 2.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-weld-turning.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene) {
    constexpr double dt = 1e-3;
    const bool mate = scene == 7 || (scene < 6 && scene % 2 == 0);
    const bool hinged = scene < 2 || scene == 4;
    const double offset = scene >= 6 ? 10 : 1;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(hinged ? ChVector3d(0, -9.81, 0) : VNULL);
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
    b1->SetMass(1.5);
    b1->SetInertiaXX({0.02, 0.03, 0.04});
    b2->SetMass(3);
    b2->SetInertiaXX({0.2, 0.25, 0.3});
    const ChVector3d p1 = hinged ? ChVector3d(0.5, 0.2, 0) : ChVector3d(0.3, -0.2, 0.1);
    const ChVector3d p2 = hinged ? ChVector3d(0.1, 0, 0) : ChVector3d(0, 0, 0);
    const ChQuaterniond q1 = hinged ? QUNIT : QuatFromAngleY(0.5);
    const ChQuaterniond q2 = hinged ? QUNIT : QuatFromAngleX(0.3);
    const ChVector3d w = hinged ? ChVector3d(0, 0, 3) : ChVector3d(1, 2, 5);
    b1->SetPos(p1);
    b1->SetRot(q1);
    b2->SetPos(p2);
    b2->SetRot(q2);
    const ChVector3d point = hinged ? ChVector3d(0.4, 0.1, 0.05) : ChVector3d(0.1, 0, 0.2);
    if (hinged) {
        auto hinge = chrono_types::make_shared<ChLinkLockRevolute>();
        hinge->Initialize(b2, truss, ChFramed(VNULL));
        sys.AddLink(hinge);
    }
    std::shared_ptr<ChLink> joint;
    if (scene == 4 || scene == 8) {
        auto ball = chrono_types::make_shared<ChLinkLockSpherical>();
        ball->Initialize(b1, b2, ChFramed(point));
        sys.AddLink(ball);
        joint = ball;
    } else if (scene == 5) {
        auto ball = chrono_types::make_shared<ChLinkMateSpherical>();
        ball->Initialize(b1, b2, ChFramed(point));
        sys.AddLink(ball);
        joint = ball;
    } else if (mate) {
        auto weld = chrono_types::make_shared<ChLinkMateFix>();
        weld->Initialize(b1, b2, ChFramed(point));
        sys.AddLink(weld);
        joint = weld;
    } else {
        auto weld = chrono_types::make_shared<ChLinkLockLock>();
        weld->Initialize(b1, b2, ChFramed(point));
        sys.AddLink(weld);
        joint = weld;
    }
    // Displace body 1 after the weld is set up, then set velocities after the rotations.
    b1->SetPos(p1 + offset * ChVector3d(4e-4, -3e-4, 2e-4));
    b1->SetRot(q1 * QuatFromAngleAxis(offset * 9e-4, ChVector3d(0.6, 0, 0.8)));
    b2->SetAngVelParent(w);
    b2->SetPosDt(Vcross(w, p2 - (hinged ? VNULL : p2)));
    b1->SetAngVelParent(w);
    b1->SetPosDt(Vcross(w, p1 - (hinged ? VNULL : p2)));
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](ChQuaterniond q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (int step = 1; step <= 150; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("integration failed");
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        for (auto& b : {b1, b2}) {
            vec(b->GetPos());
            quat(b->GetRot());
            vec(b->GetPosDt());
            vec(b->GetAngVelParent());
        }
        const auto f1 = joint->GetFrame1Abs();
        const auto f2 = joint->GetFrame2Abs();
        const auto r1 = joint->GetReaction1();
        const auto r2 = joint->GetReaction2();
        vec(f1.TransformDirectionLocalToParent(r1.force));
        vec(f1.TransformDirectionLocalToParent(r1.torque));
        vec(f2.TransformDirectionLocalToParent(r2.force));
        vec(f2.TransformDirectionLocalToParent(r2.torque));
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 9; i++)
        run(i);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
