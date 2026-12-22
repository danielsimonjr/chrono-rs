#!/usr/bin/env bash
# bash hydraulic-arm.sh BUILD OUT
# Two rate-controlled cylinders on a pin-jointed arm, one with a throttle.
set -euo pipefail
[[ $# == 2 ]] || exit 2
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hydraulic-arm.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkRevolute.h"
#include <array>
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

// First trial uses opposed actuators on one link. The second moves the
// throttled actuator across the elbow and couples two moving links.
void run(bool elbow) {
    constexpr double dt = 1./8192;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration({0,0,-9.8});
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);

    using Body = std::shared_ptr<ChBody>;
    auto base = std::make_shared<ChBody>();
    auto boom = std::make_shared<ChBody>();
    auto tool = std::make_shared<ChBody>();
    base->SetFixed(true);
    boom->SetMass(360);
    boom->SetPos({.5,0,0});
    boom->SetInertiaXX({9,24,32});
    tool->SetMass(120);
    tool->SetPos({1.375,0,0});
    tool->SetInertiaXX({4,7,9});
    for (auto body : {base,boom,tool})
        sys.AddBody(body);
    auto hinge = [&](Body a, Body b, ChVector3d p) {
        auto link = std::make_shared<ChLinkRevolute>();
        link->Initialize(a,b,ChFrame<>(p,QuatFromAngleX(CH_PI_2)));
        sys.AddLink(link);
        return link;
    };
    auto root = hinge(base,boom,VNULL);
    auto wrist = hinge(boom,tool,VECT_X);
    std::array<std::shared_ptr<ChHydraulicActuatorBase>,2> motors = {
        std::make_shared<ChHydraulicActuator2>(), std::make_shared<ChHydraulicActuator3>()};
    std::array<std::shared_ptr<ChFunction>,2> inputs = {
        std::make_shared<ChFunctionRamp>(1.125,-768), std::make_shared<ChFunctionRamp>(-.875,640)};
    const Body a[] = {base,elbow ? boom : base};
    const Body b[] = {boom,elbow ? tool : boom};
    const ChVector3d local_a[] = {{.25,.125,-.5},{.25,-.125,elbow ? .375 : .5}};
    const ChVector3d local_b[] = {{.25,-.125,0},{elbow ? -.125 : .25,.125,0}};
    double length[2];
    for (int i=0;i<2;++i) {
        length[i] = (a[i]->TransformPointLocalToParent(local_a[i]) -
                     b[i]->TransformPointLocalToParent(local_b[i])).Length();
        motors[i]->SetInputFunction(inputs[i]);
        motors[i]->SetActuatorInitialLength(length[i]);
        motors[i]->Initialize(a[i],b[i],true,local_a[i],local_b[i]);
        sys.Add(motors[i]);
    }

    for (int step=1;step<=32;++step) {
        double start = sys.GetChTime();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("failed hydraulic arm step");
        std::cout << elbow << ',' << step << ',' << sys.GetChTime();
        ChVector3d boom_force, boom_moment;
        for (int i=0;i<2;++i) {
            auto& m = motors[i];
            auto p = m->GetCylinderPressures();
            auto pa = m->GetPoint1Abs();
            auto pb = m->GetPoint2Abs();
            auto dir = (pa-pb).GetNormalized();
            auto va = a[i]->PointSpeedLocalToParent(local_a[i]);
            auto vb = b[i]->PointSpeedLocalToParent(local_b[i]);
            auto f = m->GetActuatorForce() * dir;
            auto ta = Vcross(pa-a[i]->GetPos(),f);
            auto tb = Vcross(pb-b[i]->GetPos(),-f);
            boom_force += a[i] == boom ? f : -f;
            boom_moment += a[i] == boom ? ta : tb;
            std::cout << ',' << inputs[i]->GetVal(start) << ',' << m->GetValvePosition() << ','
                      << p[0] << ',' << p[1] << ',' << (i ? m->GetStates()(3) : 0)
                      << ',' << (pa-pb).Length()-length[i] << ',' << Vdot(dir,va-vb)
                      << ',' << m->GetActuatorForce();
            xyz(pa); xyz(pb); xyz(f); xyz(ta); xyz(tb);
        }
        auto omega = boom->GetAngVelLocal();
        auto expected = boom->TransformDirectionParentToLocal(boom_moment) -
                        Vcross(omega,boom->GetInertia()*omega);
        if ((boom_force+boom->GetMass()*sys.GetGravitationalAcceleration()-boom->GetAppliedForce()).Length()>1e-8 ||
            (expected-boom->GetAppliedTorque()).Length()>1e-8)
            throw std::runtime_error("joint actuator wrench imbalance");
        for (auto body : {boom,tool}) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
            xyz(body->GetAppliedForce());
            xyz(body->GetAppliedTorque());
        }
        for (auto joint : {root,wrist}) {
            auto frame = joint->GetFrame1Abs();
            auto load = joint->GetReaction1();
            xyz(frame.TransformDirectionLocalToParent(load.force));
            xyz(frame.TransformDirectionLocalToParent(load.torque));
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(false);
    run(true);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
