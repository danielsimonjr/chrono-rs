#!/usr/bin/env bash
# Closed-loop forward dynamics of the six-axis IndustrialRobot6dof.
# Rows: step,time, 6x(angle,rate,command,error,drift) grouped by field,
# parent hinge reaction xyz for each joint, TCP position and WXYZ rotation.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono_core build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/robot-torque.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/arm.cpp" <<'CPP'
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/industrial/IndustrialRobot6dof.h"
#include <array>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC system;
    system.SetNumThreads(1);
    system.SetSolverType(ChSolver::Type::SPARSE_QR);
    system.SetGravitationalAcceleration({0,-9.81,0});
    ChFramed base({.125,-.5,1.25},QuatFromAngleX(.5)*QuatFromAngleY(-.375));
    industrial::IndustrialRobot6dof robot(&system,{.180,.250,.317,.258},base);
    auto bodies = robot.GetBodies();
    // Leave the original passive revolutes intact. Replace only the imposed
    // angles with free-spindle torque motors on the same joint frames.
    robot.SetMotorsDisabled(true);
    std::vector<std::shared_ptr<ChLinkMateRevolute>> hinges;
    for (auto link : system.GetLinks())
        if (auto mate = std::dynamic_pointer_cast<ChLinkMateRevolute>(link))
            hinges.push_back(mate);
    if (hinges.size()!=6) throw std::runtime_error("expected 6 passive hinges");
    std::array<std::shared_ptr<ChLinkMotorRotationTorque>,6> motors;
    std::array<std::shared_ptr<ChFunctionConst>,6> laws;
    for (int i=0; i<6; ++i) {
        bodies[i+1]->SetMass(.5+.25*i);
        auto motor = std::make_shared<ChLinkMotorRotationTorque>();
        motor->SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::FREE);
        motor->Initialize(bodies[i+1],bodies[i],hinges[i]->GetFrame2Abs());
        laws[i]=std::make_shared<ChFunctionConst>(0.);
        motor->SetTorqueFunction(laws[i]);
        system.AddLink(motor);
        motors[i]=motor;
    }
    system.Update(0.);
    const auto tcp=robot.GetMarkerTCP()->GetAbsCoordsys();
    auto payload=std::make_shared<ChBody>();
    payload->SetMass(2.75);
    payload->SetPos(tcp.TransformPointLocalToParent({-.12,.08,.155}));
    payload->SetRot(tcp.rot);
    payload->SetInertiaXX({.04,.065,.085});
    system.AddBody(payload);
    auto fixed=std::make_shared<ChLinkMateFix>();
    fixed->Initialize(payload,bodies[6]);
    system.AddLink(fixed);
    system.Update(0.);

    constexpr double dt=1./128;
    constexpr double amplitude[]={.5,.25,-.375,.625,.375,-.5};
    for (int step=1;step<=128;++step) {
        std::array<double,6> error;
        for (int i=0;i<6;++i) {
            const double w=(i==2 || i==3 ? 4 : 2)*CH_PI;
            const double a=w*system.GetChTime();
            error[i]=amplitude[i]*std::sin(a)-motors[i]->GetMotorAngle();
            const double rate=amplitude[i]*w*std::cos(a)-motors[i]->GetMotorAngleDt();
            laws[i]->SetConstant(100*error[i]+12*rate);
        }
        if (!system.DoStepDynamics(dt)) throw std::runtime_error("failed step");
        std::cout << step << ',' << system.GetChTime();
        for (auto& m : motors) std::cout << ',' << m->GetMotorAngle();
        for (auto& m : motors) std::cout << ',' << m->GetMotorAngleDt();
        for (auto& m : motors) std::cout << ',' << m->GetMotorTorque();
        for (auto e : error) std::cout << ',' << e;
        for (auto& h : hinges) std::cout << ',' << (h->GetFrame1Abs().GetPos()-h->GetFrame2Abs().GetPos()).Length();
        for (auto& h : hinges) {
            const auto r=h->GetReaction2().force;
            std::cout << ',' << r.x() << ',' << r.y() << ',' << r.z();
        }
        const auto p=robot.GetMarkerTCP()->GetAbsCoordsys();
        std::cout << ',' << p.pos.x() << ',' << p.pos.y() << ',' << p.pos.z()
                  << ',' << p.rot.e0() << ',' << p.rot.e1() << ',' << p.rot.e2() << ',' << p.rot.e3() << '\n';
    }
}
CPP
models="$root/src/chrono_models/robot/industrial"
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/arm.cpp" \
    "$models/IndustrialRobot.cpp" "$models/IndustrialRobot6dof.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/arm"
"$tmp/arm" > "$out/cpp.csv"
awk -F, '
    NF!=57 || $1!=NR || $2!=NR/128 {exit 1}
    {
        for (i=9; i<=14; ++i) {
            if (prev[i]*$i<0) reversals[i]++
            prev[i]=$i
        }
    }
    END {
        if (NR!=128) exit 1
        for (i=9; i<=14; ++i) if (reversals[i]<2) exit 1
    }
' "$out/cpp.csv"
