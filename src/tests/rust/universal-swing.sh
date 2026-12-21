#!/usr/bin/env bash
# Usage: bash universal-swing.sh BUILD OUT
# Extend utest_JOINT_universal.cpp to two moving bodies with offset mass centers.
# cpp.csv: step,time, then A and B (COM position, orientation WXYZ, linear
# and angular velocities, anchor, reaction force, anchor moment, COM moment),
# relative quaternion A^-1 B, anchor gap B-A, dot(X_A,Y_B). All vectors world.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/universal-swing.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void vec(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void quat(const ChQuaterniond& q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

void report(const ChBody& body, ChFramed anchor, ChWrenchd reaction) {
    vec(body.GetPos());
    quat(body.GetRot());
    vec(body.GetPosDt());
    vec(body.GetAngVelParent());
    vec(anchor.GetPos());
    vec(anchor.GetRot().Rotate(reaction.force));
    vec(anchor.GetRot().Rotate(reaction.torque));
    auto world = anchor.TransformWrenchLocalToParent(reaction);
    vec(ChFramed(body.GetPos(), QUNIT).TransformWrenchParentToLocal(world).torque);
}

int main() {
    std::cout << std::setprecision(17);
    constexpr double dt = 1. / 1024;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(50);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    const ChVector3d point(.5, -.25, 1), drift(.125, .25, -.0625);
    auto moving = [&](double mass, ChVector3d inertia, ChVector3d arm, ChVector3d omega, double load) {
        auto body = chrono_types::make_shared<ChBody>();
        sys.AddBody(body);
        body->SetMass(mass);
        body->SetInertiaXX(inertia);
        body->SetPos(point + arm);
        body->SetPosDt(drift + Vcross(omega, arm));
        body->SetAngVelParent(omega);
        body->AccumulateForce(body->AddAccumulator(), {0,0,load}, body->GetPos(), false);
        return body;
    };
    auto a = moving(2, {.5,.625,.375}, {.125,.0625,.5}, {1.5,0,0}, 8);
    auto b = moving(1, {.375,.25,.3125}, {-.0625,.125,-.75}, {0,-1.25,0}, -8);
    auto joint = chrono_types::make_shared<ChLinkUniversal>();
    joint->Initialize(a,b,ChFramed(point,QUNIT));
    sys.AddLink(joint);
    for (int step=1; step<=4096; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step!=1 && step%64!=0) continue;
        std::cout << step << ',' << sys.GetChTime();
        auto first = joint->GetFrame1Abs();
        auto second = joint->GetFrame2Abs();
        report(*a,first,joint->GetReaction1());
        report(*b,second,joint->GetReaction2());
        quat(a->GetRot().GetConjugate() * b->GetRot());
        vec(second.GetPos()-first.GetPos());
        std::cout << ',' << Vdot(a->GetRot().Rotate(VECT_X),b->GetRot().Rotate(VECT_Y)) << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
