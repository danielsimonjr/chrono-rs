#!/usr/bin/env bash
# Usage: bash joint-prismatic.sh BUILD OUT
# First 0.5 s of utest_JOINT_prismatic.cpp, lock formulation, Case 02.
# Repeat after a global rotation about (1,1,1). The joint frame is marker 2.
# Headerless cpp.csv: scene,step,time,world position[3],rotation[wxyz],velocity[3],
# marker displacement in joint axes[3], GetReaction2 force[3] and torque[3] in joint axes.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-prismatic.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(int scene, const ChQuaterniond& global) {
    constexpr double dt = 5e-4;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(global.Rotate({0,0,-9.80665}));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(300);
    sys.GetSolver()->AsIterative()->SetTolerance(dt * 1e-6);

    auto base = chrono_types::make_shared<ChBody>();
    sys.AddBody(base);
    base->SetFixed(true);
    base->SetRot(global);
    auto slider = chrono_types::make_shared<ChBody>();
    sys.AddBody(slider);
    auto point = global.Rotate({1,2,3});
    auto rotation = global * QuatFromAngleX(-CH_PI_4);
    slider->SetPos(point + rotation.Rotate({2,0,0}));
    slider->SetRot(rotation);
    slider->SetMass(1);
    slider->SetInertiaXX({.04,.1,.1});

    auto joint = chrono_types::make_shared<ChLinkLockPrismatic>();
    joint->Initialize(slider,base,ChFramed(point,rotation));
    sys.AddLink(joint);
    sys.DoAssembly(AssemblyAnalysis::Level::FULL);
    for (int step=1;step<=1000;++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (step!=1 && step%20!=0) continue;
        const auto& q = slider->GetRot();
        auto offset = slider->GetPos() + q.Rotate({-2,0,0}) - point;
        auto vec = [](ChVector3d v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        std::cout << scene << ',' << step << ',' << sys.GetChTime();
        vec(slider->GetPos());
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(slider->GetPosDt());
        vec(rotation.RotateBack(offset));
        vec(joint->GetReaction2().force);
        vec(joint->GetReaction2().torque);
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    run(0, QUNIT);
    run(1, ChQuaterniond(.5,.5,.5,.5));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
