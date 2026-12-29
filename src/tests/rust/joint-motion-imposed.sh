#!/usr/bin/env bash
# Usage: bash joint-motion-imposed.sh BUILD OUT
# ChLinkMotionImposed with ChFunctionPositionXYZFunctions and ChFunctionRotationABCFunctions.
# Scene 0: second body fixed, Cardan XYZ, ramp, sine and constant laws, a start error of 0.05 m.
# Scene 1: two free bodies with different frames, Cardan XYZ. Scene 2: fixed second body, Euler ZXZ.
# Headerless cpp.csv: scene,step,time, then for body 1 and body 2: position[3], rotation[wxyz],
# velocity[3], world angular velocity[3]; then the six multipliers read through
# IntStateGatherReactions (x, y, z, rx, ry, rz); then for each body the constraint force[3] in world
# axes (m dv/dt - m g) and the constraint torque[3] in body axes (I dw_local/dt, isotropic inertia).
# A fixed body reports zero loads.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-motion-imposed.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkMotionImposed.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

struct Scene {
    RotRepresentation sequence;
    std::shared_ptr<ChFunction> fx, fy, fz, fa, fb, fc;
    ChFramed frame1, frame2;  // absolute
    ChQuaterniond q1, q2;
    ChVector3d x1, x2;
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
    b1->SetPos(s.x1);
    b1->SetRot(s.q1);
    b2->SetPos(s.x2);
    b2->SetRot(s.q2);
    b1->SetPosDt(s.v1);
    b1->SetAngVelParent(s.w1);
    if (!s.fixed_second) {
        b2->SetPosDt(s.v2);
        b2->SetAngVelParent(s.w2);
    }
    auto pos = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
    pos->SetFunctionX(s.fx);
    pos->SetFunctionY(s.fy);
    pos->SetFunctionZ(s.fz);
    auto rot = chrono_types::make_shared<ChFunctionRotationABCFunctions>();
    rot->SetRotationRepresentation(s.sequence);
    rot->SetFunctionAngleA(s.fa);
    rot->SetFunctionAngleB(s.fb);
    rot->SetFunctionAngleC(s.fc);
    auto joint = chrono_types::make_shared<ChLinkMotionImposed>();
    joint->Initialize(b1, b2, false, s.frame1, s.frame2);
    joint->SetPositionFunction(pos);
    joint->SetRotationFunction(rot);
    sys.AddLink(joint);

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
        ChVectorDynamic<> L(6);
        L.setZero();
        item.IntStateGatherReactions(0, L);
        for (int i = 0; i < 6; i++) std::cout << ',' << L(i);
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
    auto fn = [](double v) { return chrono_types::make_shared<ChFunctionConst>(v); };
    auto ramp = [](double a, double b) { return chrono_types::make_shared<ChFunctionRamp>(a, b); };
    auto sine = [](double a, double f, double p, double sh) { return chrono_types::make_shared<ChFunctionSine>(a, f, p, sh); };
    const ChQuaterniond id = QUNIT;
    run(0, {RotRepresentation::CARDAN_ANGLES_XYZ, ramp(0, 0.5), sine(0.1, 1.5, 0, 0), fn(0.05), ramp(0, 0.4), sine(0.1, 0.8, 0, 0),
            fn(0), ChFramed(ChVector3d(0.1, 0.2, 0.3), QuatFromAngleY(0.3)), ChFramed(ChVector3d(0.1, 0.2, 0.3), QuatFromAngleY(0.3)),
            QuatFromAngleY(0.3), QuatFromAngleY(0.3), {0.1, 0.2, 0.3}, {0.1, 0.2, 0.3}, true, {0, 0, 0.1}, {0.1, 0, 0.2}, {}, {}});
    run(1, {RotRepresentation::CARDAN_ANGLES_XYZ, sine(0.2, 1.0, 0.3, 0.1), ramp(0.05, -0.3), fn(-0.02), sine(0.3, 0.7, 0, 0.1),
            ramp(0.1, 0.2), sine(0.2, 1.2, 0.4, 0),
            ChFramed(ChVector3d(0, 0, 0), QuatFromAngleX(0.2)), ChFramed(ChVector3d(0.05, -0.02, 0), QuatFromAngleZ(0.4)),
            QuatFromAngleX(0.2), QuatFromAngleAxis(0.5, n(1, 1, 0)), {0, 0, 0}, {0.05, -0.02, 0}, false, {0, 0.1, 0},
            {0.2, 0, 0.1}, {0.05, 0, 0}, {0, 0.1, 0.1}});
    run(2, {RotRepresentation::EULER_ANGLES_ZXZ, ramp(0.02, 0.1), fn(0), sine(0.05, 2.0, 0, 0), ramp(0.3, 0.2), fn(0.5),
            ramp(0, 0.3), ChFramed(ChVector3d(0.2, -0.1, 0.4), id), ChFramed(ChVector3d(0.2, -0.1, 0.4), id), id, id,
            {0.2, -0.1, 0.4}, {0.2, -0.1, 0.4}, true, {}, {}, {}, {}});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
