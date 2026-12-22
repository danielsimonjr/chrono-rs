#!/usr/bin/env bash
# bash hydraulic-rack.sh BUILD OUT
# An off-centre hydraulic ram drives a rack along a fixed or pivoting guide.
set -euo pipefail
[[ $# == 2 ]] || exit 2
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-rack.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChHydraulicActuator.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

// The first three trials place the slide along Y as in vehicle rack-pinion
// steering. The last one uses an oblique axis on differently oriented bodies.
// Use a physical hydraulic cylinder instead of its prescribed position.
// ChLinkLock references marker 2, so the guide is passed second.
void run(int scene) {
    constexpr double dt = 1./8192;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration({0,0,-9.8});
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto ground = std::make_shared<ChBody>();
    auto guide = std::make_shared<ChBody>();
    auto rack = std::make_shared<ChBody>();
    ground->SetFixed(true);
    const bool pivot = scene==1 || scene==3;
    guide->SetFixed(!pivot);
    guide->SetMass(180);
    guide->SetPos({.25,0,0});
    guide->SetInertiaXX({4,12,14});
    rack->SetMass(24);
    rack->SetPos({.375,.25,.125});
    rack->SetInertiaXX({.25,.5,1});
    if (scene==3) {
        guide->SetRot({.5,-.5,.5,.5});
        rack->SetRot({.5,.5,.5,.5});
    }
    for (auto body : {ground,guide,rack}) sys.AddBody(body);

    auto link = std::make_shared<ChLinkLockPrismatic>();
    const auto orientation = scene==3 ? ChQuaterniond(.8,.6,0,0) : QuatFromAngleX(CH_PI_2);
    link->Initialize(rack,guide,ChFrame<>({.375,.125,.25},orientation));
    sys.AddLink(link);
    auto pin = std::make_shared<ChLinkRevolute>();
    if (pivot) {
        pin->Initialize(ground,guide,ChFrame<>(VNULL,QUNIT));
        sys.AddLink(pin);
    }
    auto ram = std::make_shared<ChHydraulicActuator2>();
    auto input = std::make_shared<ChFunctionRamp>(.875,-512);
    ChVector3d p(.5,-.5,0), r(-.125,0,.125);
    double length = (p-rack->TransformPointLocalToParent(r)).Length();
    ram->SetInputFunction(input);
    ram->SetActuatorInitialLength(length);
    ram->Initialize(ground,rack,true,p,r);
    sys.Add(ram);
    if (scene==2) {
        // Apply a small transverse and angular misalignment after assembly.
        rack->SetPos(rack->GetPos()+ChVector3d(1./4096,0,-1./8192));
        rack->SetRot(QuatFromAngleY(1./2048));
    }
    for (int step=1;step<=32;++step) {
        auto previous = rack->GetPosDt();
        auto frame = link->GetFrame2Abs();
        auto pre = rack->TransformPointLocalToParent(r);
        auto force = step>1 ? (pre-p).GetNormalized()*ram->GetActuatorForce() : VNULL;
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("failed hydraulic rack step");
        auto pressure = ram->GetCylinderPressures();
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << ram->GetValvePosition()
                  << ',' << pressure[0] << ',' << pressure[1] << ',' << ram->GetActuatorForce()
                  << ',' << (ram->GetPoint2Abs()-ram->GetPoint1Abs()).Length()-length;
        for (auto body : {guide,rack}) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        auto load = link->GetReaction2();
        auto accepted = link->GetFrame2Abs();
        xyz(accepted.TransformDirectionLocalToParent(load.force));
        xyz(accepted.TransformDirectionLocalToParent(load.torque));
        if (pivot) {
            auto reaction = pin->GetReaction1();
            xyz(pin->GetFrame1Abs().TransformDirectionLocalToParent(reaction.force));
            xyz(pin->GetFrame1Abs().TransformDirectionLocalToParent(reaction.torque));
        } else {
            xyz(VNULL);
            xyz(VNULL);
        }
        std::cout << '\n';
        // The reporting frame moves with the guide after state scatter.
        // Apply the same multiplier at the incoming pose for impulse balance.
        if (step>1) {
            auto accel = sys.GetGravitationalAcceleration() +
                         (force-frame.TransformDirectionLocalToParent(load.force))/rack->GetMass();
            if ((rack->GetPosDt()-previous-dt*accel).Length()>1e-10)
                throw std::runtime_error("rack impulse imbalance");
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene=0;scene<4;++scene) run(scene);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
