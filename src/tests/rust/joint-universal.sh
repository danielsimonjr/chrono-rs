#!/usr/bin/env bash
# Usage: bash joint-universal.sh BUILD OUT
# First 0.5 s of utest_JOINT_universal.cpp cases 1 and 2 plus an offset,
# oblique pendulum with two active axes and a nonzero constraint torque.
# Headerless cpp.csv: scene,step,time,position[3],rotation[wxyz],velocity[3],
# angular velocity[3], anchor error B-A[3], X_A dot Y_B, reaction force[3]
# and torque[3] at the joint on ground A. All vectors use world axes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-universal.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene, const ChQuaterniond& rotation) {
    constexpr double dt = 5e-4;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0,0,-9.80665});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-4);

    auto base = chrono_types::make_shared<ChBody>();
    sys.AddBody(base);
    base->SetFixed(true);
    auto point = scene == 2 ? ChVector3d(1,2,3) : VNULL;
    auto arm = ChVector3d(scene == 2 ? .25 : 0,0,-2);
    auto pendulum = chrono_types::make_shared<ChBody>();
    sys.AddBody(pendulum);
    pendulum->SetPos(point + rotation.Rotate(arm));
    pendulum->SetRot(rotation);
    pendulum->SetMass(1);
    pendulum->SetInertiaXX({.1,.1,.04});

    auto joint = chrono_types::make_shared<ChLinkUniversal>();
    joint->Initialize(base,pendulum,ChFramed(point,rotation));
    sys.AddLink(joint);
    for (int step=1;step<=1000;++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step!=1 && step%20!=0) continue;
        const auto& q = pendulum->GetRot();
        auto offset = pendulum->GetPos() - q.Rotate(arm) - point;
        auto vec = [](ChVector3d v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        vec(pendulum->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(pendulum->GetPosDt());
        vec(pendulum->GetAngVelParent());
        vec(offset);
        std::cout << ',' << Vdot(rotation.Rotate(VECT_X),q.Rotate(VECT_Y));
        // GetReaction2 gives the wrench on B in marker B axes.
        auto marker = q * joint->GetFrame2Rel().GetRot();
        vec(-marker.Rotate(joint->GetReaction2().force));
        vec(-marker.Rotate(joint->GetReaction2().torque));
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, QuatFromAngleX(CH_PI_2));
    run(1, QuatFromAngleY(CH_PI_2));
    run(2, QuatFromAngleX(CH_PI_4));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
