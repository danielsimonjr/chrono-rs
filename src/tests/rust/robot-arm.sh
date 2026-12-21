#!/usr/bin/env bash
# Usage: bash robot-arm.sh BUILD OUT (shared Chrono_core)
# 2 bases x 25 postures. Fields are base index, six angles, six motor torques,
# world tool position + quaternion and six body centers of mass.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/arm.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/industrial/IndustrialRobot6dof.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 2; ++id) {
        ChSystemNSC system;
        system.SetSolverType(ChSolver::Type::SPARSE_QR);
        system.SetGravitationalAcceleration({0, -9.81, 0});
        ChFramed base;
        if (id)
            base = ChFramed({0.125, -0.5, 1.25}, QuatFromAngleX(0.5) * QuatFromAngleY(-0.375));
        industrial::IndustrialRobot6dof robot(&system, {0.180, 0.250, 0.317, 0.258}, base);
        auto motors = robot.GetMotionFunctions();
        auto bodies = robot.GetBodies();
        auto xyz = [](const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
        for (int i = 0; i <= 24; ++i) {
            double t = i * CH_PI / 12;
            std::array<double, 6> joints = {0.5 * sin(t), 0.25 * sin(t), -0.375 * sin(2*t),
                                             0.625 * sin(2*t), 0.375 * sin(t), -0.5 * sin(t)};
            for (int j = 0; j < 6; ++j)
                motors[j]->SetSetpointAndDerivatives(joints[j], 0, 0);
            auto flag = system.DoAssembly(AssemblyAnalysis::Level::FULL, 50, 1e-12, 1e-12, 1e-12);
            if (flag < AssemblyAnalysis::ExitFlag::SUCCESS || flag > AssemblyAnalysis::ExitFlag::ABSTOL_UPDATE)
                throw std::runtime_error("Arm assembly failed " + std::to_string(int(flag)));
            auto tcp = robot.GetMarkerTCP()->GetAbsCoordsys();
            auto torque = robot.GetMotorsForce();
            std::cout << id;
            for (double angle : joints)
                std::cout << ',' << angle;
            for (int j = 0; j < 6; ++j)
                std::cout << ',' << torque[j];
            xyz(tcp.pos);
            std::cout << ',' << tcp.rot.e0() << ',' << tcp.rot.e1() << ',' << tcp.rot.e2() << ',' << tcp.rot.e3();
            for (int j = 1; j <= 6; ++j)
                xyz(bodies[j]->GetPos());
            std::cout << '\n';
        }
    }
}
CPP
models="$root/src/chrono_models/robot/industrial"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/arm.cpp" \
    "$models/IndustrialRobot.cpp" "$models/IndustrialRobot6dof.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/arm"
"$out/arm" > "$out/cpp.csv"
