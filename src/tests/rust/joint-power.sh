#!/usr/bin/env bash
# Usage: bash joint-power.sh BUILD OUT
# Two nested speed motors on the driven loop and a pair of coaxial flywheels.
# Compare measured power against both independently reported reaction wrenches.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-power.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include <cmath>
#include "chrono/functions/ChFunctionConst.h"
using namespace chrono;

constexpr double dt = 1. / 1024;

double power_on(const ChBody& body, const ChFramed& marker, const ChWrenchd& w) {
    auto omega = body.GetAngVelParent();
    auto velocity = body.GetPosDt() + Vcross(omega, marker.GetPos() - body.GetPos());
    return Vdot(marker.GetRot().Rotate(w.force), velocity) + Vdot(marker.GetRot().Rotate(w.torque), omega);
}

struct Meter {
    double work = 0, work_a = 0, work_b = 0;

    void sample(double effort, double rate, double pa, double pb) {
        const double power = effort * rate;
        if (!std::isfinite(power) || std::abs(power - pa - pb) > 1e-9)
            throw std::runtime_error("motor power imbalance");
        work += dt * power;
        work_a += dt * pa;
        work_b += dt * pb;
        for (auto v : {effort, rate, power, work, pa, pb, work_a, work_b})
            std::cout << ',' << v;
    }
};

void run(bool tracked) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    // Finite sweeps leave a measurable residual for the drift corrector.
    sys.GetSolver()->AsIterative()->SetMaxIterations(12);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetMaxPenetrationRecoverySpeed(.6);
    auto body = [&](double mass, ChVector3d p, bool fixed = false) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(mass);
        b->SetInertiaXX({.5,.5,.5});
        b->SetPos(p);
        b->SetFixed(fixed);
        sys.AddBody(b);
        return b;
    };
    auto ground = body(1, VNULL, true);
    auto base = body(1.5, {0,0,.125});
    auto a = body(2, {0,0,.375});
    auto b = body(1, {.625,-.125,.125});
    auto c = body(3, {1.25,.25,-.375});
    auto linear = [&](auto input, auto output, auto command) {
        ChFramed mount(output->GetPos(), QUNIT);
        auto guide = chrono_types::make_shared<ChLinkLockPrismatic>();
        guide->Initialize(output, input, mount);
        sys.AddLink(guide);
        auto motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
        motor->SetSpeedFunction(command);
        motor->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
        motor->SetAvoidPositionDrift(tracked);
        motor->Initialize(output, input, mount);
        sys.AddLink(motor);
        return motor;
    };
    auto support_command = chrono_types::make_shared<ChFunctionConst>(0.);
    auto command = chrono_types::make_shared<ChFunctionConst>(0.);
    auto support = linear(ground, base, support_command);
    auto drive = linear(base, a, command);
    ChVector3d pa(0,.25,.125), pc(1,.25,.5);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a,c,false,pa,pc);
    sys.AddLink(rod);
    auto link = [&](auto first, auto second, ChVector3d p) {
        auto u = chrono_types::make_shared<ChLinkUniversal>();
        u->Initialize(first, second, ChFramed(p, QUNIT));
        sys.AddLink(u);
    };
    link(a,b,{.25,.125,0});
    link(b,c,{1,.125,0});
    // Reversed duplicate, inserted after the two universal joints. Its
    // multiplier need not vanish at a finite PSOR iteration budget.
    auto reverse = chrono_types::make_shared<ChLinkDistance>();
    reverse->Initialize(c,a,false,pc,pa);
    sys.AddLink(reverse);
    auto rotor_a = body(1, {2,0,0});
    auto rotor_b = body(1, {2,0,0});
    for (auto rotor : {rotor_a, rotor_b}) rotor->SetAngVelParent({0,0,.25});
    auto spindle = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
    auto spin = chrono_types::make_shared<ChFunctionConst>(0.);
    spindle->SetSpeedFunction(spin);
    spindle->SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::FREE);
    spindle->AvoidAngleDrift(false);
    spindle->Initialize(rotor_b, rotor_a, ChFramed(rotor_b->GetPos(), QUNIT));
    sys.AddLink(spindle);

    Meter input, output, flywheel;
    for (int step=1; step<=128; ++step) {
        const double u = step<=16 ? .125 : step<=48 ? -.25 : step<=80 ? 0. : .125;
        const double v = step<=32 ? .25 : step<=64 ? -.375 : step<=96 ? .125 : 0.;
        support_command->SetConstant(u);
        command->SetConstant(v);
        spin->SetConstant(4.*v);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        std::cout << tracked << ',' << step << ',' << u << ',' << v
                  << ',' << base->GetPos().z() << ',' << a->GetPos().z()
                  << ',' << base->GetPosDt().z() << ',' << a->GetPosDt().z()
                  << ',' << rotor_a->GetAngVelParent().z() << ',' << rotor_b->GetAngVelParent().z()
                  << ',' << rod->GetReaction2().force.x() << ',' << reverse->GetReaction2().force.x();
        // Use complete marker wrenches. Finite sweeps leave small angular
        // residuals even on the prismatic guides.
        input.sample(support->GetMotorForce(), support->GetMotorPosDt(),
                     power_on(*ground, support->GetFrame2Abs(), support->GetReaction2()),
                     power_on(*base, support->GetFrame1Abs(), support->GetReaction1()));
        output.sample(drive->GetMotorForce(), drive->GetMotorPosDt(),
                      power_on(*base, drive->GetFrame2Abs(), drive->GetReaction2()),
                      power_on(*a, drive->GetFrame1Abs(), drive->GetReaction1()));
        flywheel.sample(spindle->GetMotorTorque(), spindle->GetMotorAngleDt(),
                        power_on(*rotor_a, spindle->GetFrame2Abs(), spindle->GetReaction2()),
                        power_on(*rotor_b, spindle->GetFrame1Abs(), spindle->GetReaction1()));
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(false);
    run(true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/cpp.csv"
