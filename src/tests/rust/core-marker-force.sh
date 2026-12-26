#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-marker-force.sh BUILD OUT [--update] (shared Chrono_core)
# Headerless OUT/core-marker-force.csv from a compiled ChSystemNSC (SPARSE_QR, EULER_IMPLICIT_LINEARIZED, gravity
# (0, 0, -1)) with one free body (mass 3, inertia (2, 3, 4)) that carries two ChMarker and three ChForce:
#   m1: FUNCTIONS, axis (0, 0.6, 0.8), X ramp(0.1, 0.5), Y sine(0.2, 1.5 Hz, 0.3), Z const 0.05, angle
#       ramp(0.2, 0.75), placed by ImposeRelativeTransform((0.3, -0.2, 0.1), QuatFromAngleY(0.4));
#   m2: zero laws, placed by ImposeAbsoluteTransform((1.5, -0.25, 2.5), QuatFromAngleZ(0.2)) and
#       UpdatedExternalTime(0, 0); before step 21 ImposeRelativeTransform((0.4, 0.1, -0.3), QuatFromAngleX(0.25))
#       and UpdatedExternalTime(t - 1/128, t) make it KEYFRAMED;
#   f1: FORCE, BODY, BODY_DIR, SetDirRel(1, 1, 0), SetApplicationPointRel(0.1, 0, 0.2), magnitude 3, modulation
#       ramp(1, -0.5), f_x const 0.25; before step 11 SetForceMagnitude(-2) and SetAlignment(WORLD_DIR);
#   f2: TORQUE, BODY, WORLD_DIR, SetDirAbs(0, 0, 1), magnitude 0.5, modulation sine(1, 2 Hz, 0.1);
#   f3: FORCE, WORLD, WORLD_DIR, SetApplicationPointAbs(1.2, -0.4, 2.1), SetDirAbs(0, 1, 1), magnitude 1, move_x
#       sine(0.1, 1 Hz), f_z const -0.5; before step 21 SetFrame(BODY).
# Before step 31 RemoveForce(f2) and RemoveMarker(m1). One row per step of 1/128 s (40 steps):
#   step, time, GetMarkers().size(), GetForces().size(), SearchMarker("m2") found, SearchForce("f3") found,
#   body position xyz, quaternion e0..e3, velocity xyz, angular velocity in body axes xyz,
#   for m1 and m2 (zeros once removed): GetMotionType, position and quaternion relative to the body, and of
#   GetAbsFrame position, quaternion, velocity, angular velocity in world axes, acceleration, angular acceleration
#   in world axes (27 values);
#   for f1, f2 and f3 (zeros once removed): GetApplicationPointAbs, GetApplicationPointRel, GetDirAbs, GetDirRel,
#   GetTotalForceAbs, GetBodyForceTorque force and torque, GetQf (28 values);
#   for m3 the 27 values of a marker, then the quaternion of GetRestCoordsys.
# m3 is the marker of a second system of the same kind with one free body (mass 2, inertia (1, 2, 4)): FUNCTIONS, axis
# (0.3, -1.2, 0.9) of length 1.53, X ramp(0.1, 0.2), angle ramp(0.4, 1.5), placed by
# ImposeRelativeTransform((0.2, 0.3, -0.1), QuatFromAngleX(0.5)).
# With --update OUT/core-body-update.csv: four calls of ChBody::Update(time, flags) of the first scene without a step, at
# 0.3 s with UPDATE_ALL, at 0.5 s with NONE, at 0.9 s with DYNAMICS after SetPosDt(3, -4, 1) and SetAngVelLocal(2, 1, -2)
# under SetLimitSpeed (2.5 m/s, 1.5 rad/s), and at 0.2 s with VISUAL_ASSETS. Rows: the call, the time, then the columns
# of the step rows from GetMarkers().size() to f3.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-marker-force.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChMarker.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void zeros(int n) {
    for (int i = 0; i < n; i++)
        std::cout << ",0";
}

static void marker(const std::shared_ptr<ChMarker>& m) {
    if (!m)
        return zeros(27);
    std::cout << ',' << static_cast<int>(m->GetMotionType());
    put(m->GetPos());
    put(m->GetRot());
    const auto& a = m->GetAbsFrame();
    put(a.GetPos());
    put(a.GetRot());
    put(a.GetPosDt());
    put(a.GetAngVelParent());
    put(a.GetPosDt2());
    put(a.GetAngAccParent());
}

static void force(const std::shared_ptr<ChForce>& f) {
    if (!f)
        return zeros(28);
    put(f->GetApplicationPointAbs());
    put(f->GetApplicationPointRel());
    put(f->GetDirAbs());
    put(f->GetDirRel());
    put(f->GetTotalForceAbs());
    ChVector3d bf, bt;
    f->GetBodyForceTorque(bf, bt);
    put(bf);
    put(bt);
    for (int i = 0; i < 7; i++)
        std::cout << ',' << f->GetQf()(i);
}

int main(int argc, char**) {
    std::cout << std::setprecision(17);
    const double dt = 1. / 128;
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetGravitationalAcceleration({0, 0, -1});
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(3);
    body->SetInertiaXX({2, 3, 4});
    body->SetPos({1, -0.5, 2});
    body->SetRot(QuatFromAngleX(0.3));
    body->SetPosDt({0.5, 0.25, -0.5});
    body->SetAngVelParent({0.25, -0.125, 0.5});
    sys.AddBody(body);

    auto m1 = chrono_types::make_shared<ChMarker>();
    m1->SetName("m1");
    body->AddMarker(m1);
    m1->SetMotionAxis({0, 0.6, 0.8});
    m1->SetMotionX(chrono_types::make_shared<ChFunctionRamp>(0.1, 0.5));
    m1->SetMotionY(chrono_types::make_shared<ChFunctionSine>(0.2, 1.5, 0.3));
    m1->SetMotionZ(chrono_types::make_shared<ChFunctionConst>(0.05));
    m1->SetMotionAngle(chrono_types::make_shared<ChFunctionRamp>(0.2, 0.75));
    m1->ImposeRelativeTransform(ChFramed({0.3, -0.2, 0.1}, QuatFromAngleY(0.4)));

    auto m2 = chrono_types::make_shared<ChMarker>();
    m2->SetName("m2");
    body->AddMarker(m2);
    m2->ImposeAbsoluteTransform(ChFramed({1.5, -0.25, 2.5}, QuatFromAngleZ(0.2)));
    m2->UpdatedExternalTime(0, 0);

    auto f1 = chrono_types::make_shared<ChForce>();
    f1->SetName("f1");
    body->AddForce(f1);
    f1->SetMode(ChForce::FORCE);
    f1->SetDirRel({1, 1, 0});
    f1->SetApplicationPointRel({0.1, 0, 0.2});
    f1->SetForceMagnitude(3);
    f1->SetMagnitudeModulation(chrono_types::make_shared<ChFunctionRamp>(1, -0.5));
    f1->SetForceModulationX(chrono_types::make_shared<ChFunctionConst>(0.25));

    auto f2 = chrono_types::make_shared<ChForce>();
    f2->SetName("f2");
    body->AddForce(f2);
    f2->SetMode(ChForce::TORQUE);
    f2->SetAlignment(ChForce::WORLD_DIR);
    f2->SetDirAbs({0, 0, 1});
    f2->SetForceMagnitude(0.5);
    f2->SetMagnitudeModulation(chrono_types::make_shared<ChFunctionSine>(1, 2, 0.1));

    auto f3 = chrono_types::make_shared<ChForce>();
    f3->SetName("f3");
    body->AddForce(f3);
    f3->SetMode(ChForce::FORCE);
    f3->SetFrame(ChForce::WORLD);
    f3->SetAlignment(ChForce::WORLD_DIR);
    f3->SetApplicationPointAbs({1.2, -0.4, 2.1});
    f3->SetDirAbs({0, 1, 1});
    f3->SetForceMagnitude(1);
    f3->SetApplicationPointModulationX(chrono_types::make_shared<ChFunctionSine>(0.1, 1));
    f3->SetForceModulationZ(chrono_types::make_shared<ChFunctionConst>(-0.5));

    if (argc > 1) {
        const UpdateFlags flags[] = {UpdateFlags::UPDATE_ALL, UpdateFlags::NONE, UpdateFlags::DYNAMICS, UpdateFlags::VISUAL_ASSETS};
        const double times[] = {0.3, 0.5, 0.9, 0.2};
        for (int n = 0; n < 4; n++) {
            if (n == 2) {
                body->SetLimitSpeed(true);
                body->SetMaxLinVel(2.5f);
                body->SetMaxAngVel(1.5f);
                body->SetPosDt({3, -4, 1});
                body->SetAngVelLocal({2, 1, -2});
            }
            body->Update(times[n], flags[n]);
            std::cout << n << ',' << times[n] << ',' << body->GetMarkers().size() << ',' << body->GetForces().size() << ",1,1";
            put(body->GetPos());
            put(body->GetRot());
            put(body->GetPosDt());
            put(body->GetAngVelLocal());
            marker(m1);
            marker(m2);
            force(f1);
            force(f2);
            force(f3);
            std::cout << '\n';
        }
        return 0;
    }

    ChSystemNSC sys3;
    sys3.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys3.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys3.SetGravitationalAcceleration({0, 0, -1});
    auto body3 = chrono_types::make_shared<ChBody>();
    body3->SetMass(2);
    body3->SetInertiaXX({1, 2, 4});
    body3->SetPos({0.5, 0, 1});
    body3->SetRot(QuatFromAngleX(0.4));
    body3->SetAngVelParent({1, -2, 0.5});
    sys3.AddBody(body3);
    auto m3 = chrono_types::make_shared<ChMarker>();
    body3->AddMarker(m3);
    m3->SetMotionAxis({0.3, -1.2, 0.9});
    m3->SetMotionX(chrono_types::make_shared<ChFunctionRamp>(0.1, 0.2));
    m3->SetMotionAngle(chrono_types::make_shared<ChFunctionRamp>(0.4, 1.5));
    m3->ImposeRelativeTransform(ChFramed({0.2, 0.3, -0.1}, QuatFromAngleX(0.5)));

    for (int n = 1; n <= 40; n++) {
        if (n == 11) {
            f1->SetForceMagnitude(-2);
            f1->SetAlignment(ChForce::WORLD_DIR);
        }
        if (n == 21) {
            f3->SetFrame(ChForce::BODY);
            m2->ImposeRelativeTransform(ChFramed({0.4, 0.1, -0.3}, QuatFromAngleX(0.25)));
            m2->UpdatedExternalTime(sys.GetChTime() - dt, sys.GetChTime());
        }
        if (n == 31) {
            body->RemoveForce(f2);
            body->RemoveMarker(m1);
        }
        sys.DoStepDynamics(dt);
        sys3.DoStepDynamics(dt);
        std::cout << n << ',' << sys.GetChTime() << ',' << body->GetMarkers().size() << ','
                  << body->GetForces().size() << ',' << (body->SearchMarker("m2") ? 1 : 0) << ','
                  << (body->SearchForce("f3") ? 1 : 0);
        put(body->GetPos());
        put(body->GetRot());
        put(body->GetPosDt());
        put(body->GetAngVelLocal());
        marker(n < 31 ? m1 : nullptr);
        marker(m2);
        force(f1);
        force(n < 31 ? f2 : nullptr);
        force(f3);
        marker(m3);
        put(m3->GetRestCoordsys().rot);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/probe.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
if [ "${3:-}" = "--update" ]; then
    "$tmp/probe" update > "$tmp/out.csv"
    mv "$tmp/out.csv" "$out/core-body-update.csv"
else
    "$tmp/probe" > "$tmp/out.csv"
    mv "$tmp/out.csv" "$out/core-marker-force.csv"
fi
