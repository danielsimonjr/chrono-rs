#!/usr/bin/env bash
# bash link-force-prismatic.sh BUILD OUT
# ChLinkLockPrismatic with ForceZ (ChLinkForce) and LimitZ cushions (ChLinkLimit).
# Headerless cpp.csv, one row per step:
#   scene, step, time, flags (0), load, then position, velocity and angular
#   velocity of the guide and of the slider, reaction force and moment on the
#   guide in world axes, slider travel along the guide axis and LimitZ violation.
# Scenes: 0 fixed guide with ForceZ modulated in time and along the stroke;
# 1 cushion only, with the unilateral rows off; 2 ForceZ with cushion and hard
# stops; 3 free rotated guide, offset anchor and a sinusoidal actuator term.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-force-prismatic.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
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
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, -10, 0});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(100);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetMaxPenetrationRecoverySpeed(.5);

    auto guide = chrono_types::make_shared<ChBody>();
    auto slider = chrono_types::make_shared<ChBody>();
    guide->SetFixed(scene != 3);
    guide->SetMass(6);
    guide->SetInertiaXX({2, 3, 4});
    slider->SetMass(2);
    slider->SetInertiaXX({.25, .5, 1});
    auto q = scene == 3 ? ChQuaterniond(.5, .5, .5, .5) : QUNIT;
    auto z = q.Rotate(VECT_Z);
    auto anchor = scene == 3 ? ChVector3d(0, .125, 0) : VNULL;
    guide->SetRot(q);
    slider->SetRot(q);
    slider->SetPosDt(z * 1.25);
    sys.AddBody(guide);
    sys.AddBody(slider);
    auto joint = chrono_types::make_shared<ChLinkLockPrismatic>();
    joint->Initialize(slider, guide, ChFrame<>(anchor, q));
    sys.AddLink(joint);

    auto& force = joint->ForceZ();
    auto& limit = joint->LimitZ();
    if (scene == 0) {
        force.SetActive(true);
        force.SetActuatorForceTorque(5);
        force.SetActuatorModulation(chrono_types::make_shared<ChFunctionRamp>(1, -0.4));
        force.SetSpringCoefficient(40);
        force.SetSpringModulation(chrono_types::make_shared<ChFunctionRamp>(1, 0.5));
        force.SetDampingCoefficient(3);
    }
    if (scene == 1) {
        limit.SetMax(.03);
        limit.SetMin(-.04);
        limit.SetMaxCushion(.02);
        limit.SetMinCushion(.02);
        limit.SetSpringCoefficientMax(20000);
        limit.SetSpringCoefficientMin(20000);
        limit.SetDampingCoefficientMax(20);
        limit.SetDampingCoefficientMin(20);
        limit.SetActive(true);
        limit.constr_lower.SetActive(false);
        limit.constr_upper.SetActive(false);
    }
    if (scene == 2) {
        force.SetActive(true);
        force.SetSpringCoefficient(40);
        force.SetDampingCoefficient(3);
        limit.SetMax(.03);
        limit.SetMin(-.04);
        limit.SetMaxCushion(.01);
        limit.SetMinCushion(.01);
        limit.SetSpringCoefficientMax(2000);
        limit.SetSpringCoefficientMin(2000);
        limit.SetDampingCoefficientMax(20);
        limit.SetDampingCoefficientMin(20);
        limit.SetActive(true);
    }
    if (scene == 3) {
        force.SetActive(true);
        force.SetActuatorForceTorque(4);
        force.SetActuatorModulation(chrono_types::make_shared<ChFunctionSine>(1.5, 3, .2, .5));
        force.SetSpringCoefficient(25);
        force.SetDampingCoefficient(2);
    }

    auto slot = slider->AddAccumulator();
    for (int step = 1; step <= 24; ++step) {
        const double load = (step <= 7 || step > 16 ? 1 : -1) * 6;
        slider->EmptyAccumulator(slot);
        slider->AccumulateForce(slot, z * load, slider->GetPos(), false);
        sys.ForceUpdate();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("slider integration failed");
        auto r = joint->GetReaction2();
        auto frame = joint->GetFrame2Abs();
        auto reaction = frame.TransformDirectionLocalToParent(r.force);
        auto moment = frame.TransformDirectionLocalToParent(r.torque);
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ",0," << load;
        for (auto body : {guide, slider}) {
            xyz(body->GetPos());
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        xyz(reaction);
        xyz(moment);
        auto p = joint->GetFrame1Abs().GetPos();
        auto travel = frame.TransformPointParentToLocal(p).z();
        std::cout << ',' << travel << ',' << limit.GetViolation(travel) << '\n';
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
