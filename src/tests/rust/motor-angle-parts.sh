#!/usr/bin/env bash
# Usage: bash motor-angle-parts.sh BUILD OUT
# GetMotorAngle, GetMotorNumTurns and GetMotorAngleWrapped of a ChLinkMotorRotationAngle (revolute spindle) that turns a
# body on the ground with the angle law -9 + 3 t rad, through -9 to 9 rad in 600 steps of 0.01 s (ChSolverSparseQR,
# EULER_IMPLICIT_LINEARIZED). The class counts turns from update to update. Headerless cpp.csv, one row before the first
# step and after every 5th step: time, GetMotorAngle, GetMotorNumTurns, GetMotorAngleWrapped.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-angle-parts.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
    sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto rotor = chrono_types::make_shared<ChBody>();
    rotor->SetRot(QuatFromAngleZ(-9));
    sys.AddBody(rotor);
    auto motor = chrono_types::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(rotor, ground, ChFramed(ChVector3d(0, 0, 0)));
    motor->SetAngleFunction(chrono_types::make_shared<ChFunctionRamp>(-9, 3));
    sys.AddLink(motor);
    sys.DoAssembly(AssemblyAnalysis::Level::FULL);
    auto row = [&] {
        std::cout << sys.GetChTime() << ',' << motor->GetMotorAngle() << ',' << motor->GetMotorNumTurns() << ','
                  << motor->GetMotorAngleWrapped() << '\n';
    };
    row();
    for (int step = 1; step <= 600; step++) {
        sys.DoStepDynamics(0.01);
        if (step % 5 == 0)
            row();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
