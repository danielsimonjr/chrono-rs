#!/usr/bin/env bash
# bash motor-linear.sh BUILD OUT
# ChLinkMotorLinearForce and ChLinkMotorLinearPosition, each with a
# ChLinkLockPrismatic guide and GuideConstraint::FREE on the motor, as in the
# speed-motor fixtures. Headerless cpp.csv, one row per step:
#   scene, step, time, 0, GetMotorForce, position, velocity and angular velocity
#   of the guide and the slider, guide reaction force and moment of the prismatic
#   joint in world axes, GetMotorPos, GetMotorPosDt.
# Scenes: 0 force law on a fixed guide; 1 force law on a free rotated guide with
# an offset anchor; 2 sinusoidal position law on a fixed guide; 3 ramp position
# law on a free rotated guide with an offset anchor.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-linear.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorLinearForce.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void run(int scene) {
    constexpr double dt = 1. / 128;
    const bool position = scene >= 2;
    const bool moving = scene == 1 || scene == 3;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, -10, 0});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(100);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetMaxPenetrationRecoverySpeed(.5);

    auto guide = chrono_types::make_shared<ChBody>();
    auto slider = chrono_types::make_shared<ChBody>();
    guide->SetFixed(!moving);
    guide->SetMass(6);
    guide->SetInertiaXX({2, 3, 4});
    slider->SetMass(2);
    slider->SetInertiaXX({.25, .5, 1});
    auto q = moving ? ChQuaterniond(.5, .5, .5, .5) : QUNIT;
    auto z = q.Rotate(VECT_Z);
    auto anchor = moving ? ChVector3d(0, .125, 0) : VNULL;
    guide->SetRot(q);
    slider->SetRot(q);
    slider->SetPosDt(z * (position ? 0 : .75));
    sys.AddBody(guide);
    sys.AddBody(slider);
    auto joint = chrono_types::make_shared<ChLinkLockPrismatic>();
    joint->Initialize(slider, guide, ChFrame<>(anchor, q));
    sys.AddLink(joint);

    std::shared_ptr<ChLinkMotorLinear> motor;
    if (position) {
        auto m = chrono_types::make_shared<ChLinkMotorLinearPosition>();
        m->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
        m->Initialize(slider, guide, ChFrame<>(anchor, q));
        if (scene == 2)
            m->SetMotionFunction(chrono_types::make_shared<ChFunctionSine>(.05, 1.5, 0, 0));
        else
            m->SetMotionFunction(chrono_types::make_shared<ChFunctionRamp>(0, .4));
        motor = m;
    } else {
        auto m = chrono_types::make_shared<ChLinkMotorLinearForce>();
        m->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
        m->Initialize(slider, guide, ChFrame<>(anchor, q));
        if (scene == 0)
            m->SetForceFunction(chrono_types::make_shared<ChFunctionSine>(8, 2, .3, 1));
        else
            m->SetForceFunction(chrono_types::make_shared<ChFunctionRamp>(2, -.5));
        motor = m;
    }
    sys.AddLink(motor);

    for (int step = 1; step <= 24; ++step) {
        sys.ForceUpdate();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("slider integration failed");
        auto r = joint->GetReaction2();
        auto frame = joint->GetFrame2Abs();
        auto force = frame.TransformDirectionLocalToParent(r.force);
        auto moment = frame.TransformDirectionLocalToParent(r.torque);
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ",0," << motor->GetMotorForce();
        for (auto body : {guide, slider}) {
            xyz(body->GetPos());
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        xyz(force);
        xyz(moment);
        std::cout << ',' << motor->GetMotorPos() << ',' << motor->GetMotorPosDt() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene = 0; scene < 4; ++scene) run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
