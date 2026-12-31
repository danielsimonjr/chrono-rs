#!/usr/bin/env bash
# bash joint-prismatic-limits.sh BUILD OUT
# ChLinkLockPrismatic::LimitZ with upper, lower and switchable stops.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-prismatic-limits.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void run(int scene) {
    constexpr double dt = 1./128;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0,-10,0});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(100);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetMaxPenetrationRecoverySpeed(.5);

    auto guide = chrono_types::make_shared<ChBody>();
    auto slider = chrono_types::make_shared<ChBody>();
    guide->SetFixed(scene!=3);
    guide->SetMass(6);
    guide->SetInertiaXX({2,3,4});
    slider->SetMass(2);
    slider->SetInertiaXX({.25,.5,1});
    bool sideways = scene==2;
    auto q = sideways ? ChQuaterniond(.5,.5,.5,.5) : QUNIT;
    auto z = q.Rotate(VECT_Z);
    auto anchor = scene==2 ? ChVector3d(0,.125,0) : VNULL;
    guide->SetRot(q);
    slider->SetRot(q);
    slider->SetPosDt(z * (scene==1 ? -1.25 : 1.25));
    sys.AddBody(guide);
    sys.AddBody(slider);
    auto joint = chrono_types::make_shared<ChLinkLockPrismatic>();
    joint->Initialize(slider,guide,ChFrame<>(anchor,q));
    auto& limit = joint->LimitZ();
    if (scene!=0) limit.SetMin(-1./32);
    if (scene!=1) limit.SetMax(1./64);
    limit.SetActive(true);
    if (scene==0) limit.constr_lower.SetActive(false);
    if (scene==1) limit.constr_upper.SetActive(false);
    sys.AddLink(joint);
    // A transverse displacement at the upper stop gives the axial load a
    // lever arm about the guide. The slider anchor stays at its mass center.
    if (scene==5) slider->SetPos({.125,0,1./64});
    // The fifth trial transfers the entire applied force through a
    // ChShaftBodyTranslation, including reversal following a stop.
    auto shaft = chrono_types::make_shared<ChShaft>();
    auto link = chrono_types::make_shared<ChShaftBodyTranslation>();
    if (scene==4) {
        shaft->SetInertia(.5);
        shaft->SetPosDt(1.25);
        sys.AddShaft(shaft);
        if (!link->Initialize(shaft,slider,VECT_Z,VNULL))
            throw std::runtime_error("invalid slide coupling");
        sys.Add(link);
    }
    auto slot = slider->AddAccumulator();
    for (int step=1;step<=24;++step) {
        if (scene==2 && step==4) limit.SetActive(false);
        if (scene==2 && step==6) limit.SetActive(true);
        const double load = (scene==1 ? -1 : 1) * (step<=7 || step>16 ? 128 : -128);
        slider->EmptyAccumulator(slot);
        double old_speed = 0;
        if (scene==4) {
            old_speed = shaft->GetPosDt();
            shaft->SetAppliedLoad(load);
        } else {
            slider->AccumulateForce(slot,z*load,slider->GetPos(),false);
        }
        sys.ForceUpdate();
        auto old_velocity = slider->GetPosDt();
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("slider integration failed");
        auto r = joint->GetReaction2();
        auto frame = joint->GetFrame2Abs();
        auto force = frame.TransformDirectionLocalToParent(r.force);
        auto moment = frame.TransformDirectionLocalToParent(r.torque);
        auto expected = 2*(slider->GetPosDt()-old_velocity)/dt;
        const double axial = scene==4 ? link->GetForceReactionOnShaft() : load;
        if (scene==4 && std::abs(.5*(shaft->GetPosDt()-old_speed)/dt-load+axial)>1e-8)
            throw std::runtime_error("shaft impulse imbalance");
        if ((z*axial + 2*sys.GetGravitationalAcceleration()-force-expected).Length() > 1e-8)
            throw std::runtime_error("slider impulse imbalance");
        const int mask = limit.IsActive() ? limit.constr_lower.IsActive()+2*limit.constr_upper.IsActive() : 0;
        std::cout << scene << ',' << step << ',' << sys.GetChTime() << ',' << mask << ',' << load;
        for (auto body : {guide,slider}) {
            xyz(body->GetPos());
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        xyz(force);
        xyz(moment);
        auto p = joint->GetFrame1Abs().GetPos();
        auto travel = frame.TransformPointParentToLocal(p).z();
        std::cout << ',' << travel << ',' << limit.GetViolation(travel);
        if (scene==4) xyz({shaft->GetPos(),shaft->GetPosDt(),axial});
        else xyz(VNULL);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int scene=0;scene<6;++scene) run(scene);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
