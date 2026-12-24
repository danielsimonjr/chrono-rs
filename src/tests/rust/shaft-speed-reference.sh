#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# bash shaft-speed-reference.sh BUILD OUT. Headerless cpp.csv.
# step, dt, drift flag, offset, shaft loads A/B, incoming auxiliary phase/rate,
# command, unit mass, applied phase increment, RHS, phase residual, velocity bias,
# time, outgoing phase/rate, solved variable, motor relative position/rate/torque,
# shaft angle/rate A then B, housing quaternion wxyz, world spin, gearbox A/B loads
# and local housing torque. Phase is in rad, auxiliary rate in rad/s.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/body.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    auto solver = std::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(6);
    solver->SetOmega(.75);
    solver->SetTolerance(0);
    solver->EnableWarmStart(true);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetGravitationalAcceleration(VNULL);
    auto a=std::make_shared<ChShaft>();
    auto b=std::make_shared<ChShaft>();
    a->SetInertia(2.);
    b->SetInertia(.5);
    a->SetPos(.25);
    b->SetPos(-.125);
    sys.AddShaft(a);
    sys.AddShaft(b);
    auto truss = std::make_shared<ChBody>();
    truss->SetMass(3);
    truss->SetInertiaXX({2,3,4});
    truss->SetRot({.8,0,.6,0});
    sys.AddBody(truss);
    auto motor = std::make_shared<ChShaftsMotorSpeed>();
    motor->Initialize(a,b);
    motor->SetSpeedFunction(std::make_shared<ChFunctionRamp>(2.,-16.));
    motor->SetOffset(.375);
    sys.Add(motor);
    ChPhysicsItem& aux=*motor;
    auto gear = std::make_shared<ChShaftsGearboxAngled>();
    ChVector3d input=VECT_Z, output=VECT_X;
    gear->Initialize(a,b,truss,input,output);
    gear->SetTransmissionRatio(-.75);
    sys.Add(gear);
    sys.Setup();
    ChState x(1,&sys);
    ChStateDelta v(1,&sys), acceleration(1,&sys);
    double time=0;
    for (int n=1; n<=48; ++n) {
        const bool drift=n<9 || n>=17;
        const double dt=n<=32 ? 1./128 : 1./256;
        motor->AvoidDrift(drift);
        if (n==25) motor->SetOffset(.3125);
        if (n==33) motor->SetSpeedFunction(std::make_shared<ChFunctionConst>(1.25));
        a->SetAppliedLoad(n<=24 ? 1. : -2.);
        b->SetAppliedLoad(n<=24 ? -3. : 2.);
        if (n==9 || n==36) {
            v(0)=n==9 ? .0625 : -.125;
            acceleration(0)=n==9 ? -3. : 1.5;
            x(0)=0.;
            aux.IntStateScatter(0,x,0,v,sys.GetChTime(),UpdateFlags{});
            aux.IntStateScatterAcceleration(0,acceleration);
        }
        sys.ForceUpdate();
        aux.IntStateGather(0,x,0,v,time);
        aux.IntStateGatherAcceleration(0,acceleration);
        ChVectorDynamic<> mass(1), rhs(1), correction(1), target(1);
        mass.setZero();
        rhs.setZero();
        correction.setZero();
        target.setZero();
        double error=0.;
        aux.IntLoadLumpedMass_Md(0,mass,error,1.);
        aux.IntLoadResidual_F(0,rhs,dt);
        double increment=rhs[0];
        aux.IntLoadResidual_Mv(0,rhs,v,1.);
        aux.IntLoadConstraint_C(0,correction,1./dt,1.,true,.6);
        aux.IntLoadConstraint_Ct(0,target,1.,1.);
        aux.VariablesFbReset();
        aux.VariablesFbLoadForces(dt);
        aux.VariablesQbLoadSpeed();
        aux.VariablesFbIncrementMq();
        if (rhs[0]!=motor->Variables().Force()[0] || error!=0. || x[0]!=0.)
            throw std::runtime_error("invalid auxiliary assembly");
        std::cout << n << ',' << dt << ',' << drift << ',' << motor->GetOffset() << ','
                  << a->GetAppliedLoad() << ',' << b->GetAppliedLoad() << ',' << v[0]
                  << ',' << acceleration[0] << ',' << motor->GetSpeedFunction()->GetVal(time)
                  << ',' << mass[0] << ',' << increment << ',' << rhs[0]
                  << ',' << correction[0] << ',' << target[0];
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("solve failed");
        aux.IntStateGather(0,x,0,v,time);
        aux.IntStateGatherAcceleration(0,acceleration);
        if (v[0]!=motor->Variables().State()[0]) throw std::runtime_error("invalid auxiliary scatter");
        std::cout << ',' << time << ',' << v[0] << ',' << acceleration[0] << ',' << motor->Variables().State()[0]
                  << ',' << motor->GetMotorPos() << ',' << motor->GetMotorPosDt() << ',' << motor->GetMotorLoad();
        for (auto s : {a,b}) std::cout << ',' << s->GetPos() << ',' << s->GetPosDt();
        auto q=truss->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        xyz(truss->GetAngVelParent());
        std::cout << ',' << gear->GetReaction1() << ',' << gear->GetReaction2();
        xyz(gear->GetTorqueReactionOnBody());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/body.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/body"
"$tmp/body" > "$out/cpp.csv"
