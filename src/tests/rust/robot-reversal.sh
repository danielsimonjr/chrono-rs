#!/usr/bin/env bash
# Usage: bash robot-reversal.sh BUILD OUT (shared Chrono_core)
# Cases 0/1 are bare, 2/3 carry a fixed payload on the same bases.
# Each row contains case index, time, measured angles, rates, accelerations
# and torques (six joints each) for coupled 1 Hz and 2 Hz reversals.
# The last 18 fields are torques with a pure moment, an offset force
# and a combined opposite force and moment applied to the tool.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/arm.cpp" <<'CPP'
#include "chrono/functions/ChFunctionSine.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/industrial/IndustrialRobot6dof.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 4; ++id) {
        ChSystemNSC system;
        system.SetNumThreads(1);
        system.SetSolverType(ChSolver::Type::SPARSE_QR);
        system.SetGravitationalAcceleration({0, -9.81, 0});
        ChFramed base;
        if (id % 2)
            base = ChFramed({0.125, -0.5, 1.25}, QuatFromAngleX(0.5) * QuatFromAngleY(-0.375));
        industrial::IndustrialRobot6dof robot(&system, {0.180, 0.250, 0.317, 0.258}, base);
        auto motors = robot.GetMotors();
        auto bodies = robot.GetBodies();
        auto tool = bodies[6];
        auto load = tool->AddAccumulator();
        if (id >= 2) {
            system.Update(0.0);
            const auto tcp = robot.GetMarkerTCP()->GetAbsCoordsys();
            auto payload = std::make_shared<ChBody>();
            payload->SetMass(2.75);
            payload->SetPos(tcp.TransformPointLocalToParent({-0.12, 0.08, 0.155}));
            payload->SetRot(tcp.rot);
            payload->SetInertiaXX({0.04, 0.065, 0.085});
            system.AddBody(payload);
            auto fixed = std::make_shared<ChLinkMateFix>();
            fixed->Initialize(payload, tool);
            system.AddLink(fixed);
        }
        const double amplitude[] = {0.5, 0.25, -0.375, 0.625, 0.375, -0.5};
        for (int j = 0; j < 6; ++j) {
            if (id % 2)
                bodies[j + 1]->SetMass(0.5 + 0.25 * j);
            motors[j]->SetMotorFunction(std::make_shared<ChFunctionSine>(amplitude[j], j == 2 || j == 3 ? 2 : 1));
        }
        for (int i = 0; i <= 32; ++i) {
            double t = i / 32.0;
            system.SetChTime(t);
            system.Update(t);
            auto flag = system.DoAssembly(AssemblyAnalysis::Level::FULL, 50, 1e-12, 1e-12, 1e-12);
            if (flag < AssemblyAnalysis::ExitFlag::SUCCESS || flag > AssemblyAnalysis::ExitFlag::ABSTOL_UPDATE)
                throw std::runtime_error("Arm assembly failed " + std::to_string(int(flag)));
            system.Update(t);
            std::cout << id << ',' << t;
            for (const auto& values : {robot.GetMotorsPos(), robot.GetMotorsPosDt(), robot.GetMotorsPosDt2(),
                                       robot.GetMotorsForce()})
                for (int j = 0; j < 6; ++j)
                    std::cout << ',' << values[j];
            const auto tcp = robot.GetMarkerTCP()->GetAbsCoordsys();
            const auto point = tcp.TransformPointLocalToParent({0.125, -0.0625, 0.25});
            const ChVector3d force(14, -27, 8);
            const ChVector3d moment(-1.5, 0.75, 3.5);
            for (int trial = 0; trial < 3; ++trial) {
                if (trial != 0)
                    tool->AccumulateForce(load, trial == 1 ? force : -force, point, false);
                if (trial != 1)
                    tool->AccumulateTorque(load, trial == 0 ? moment : -moment, false);
                auto status = system.DoAssembly(AssemblyAnalysis::Level::FULL, 50, 1e-12, 1e-12, 1e-12);
                if (status < AssemblyAnalysis::ExitFlag::SUCCESS || status > AssemblyAnalysis::ExitFlag::ABSTOL_UPDATE)
                    throw std::runtime_error("Loaded arm assembly failed " + std::to_string(int(status)));
                auto torques = robot.GetMotorsForce();
                for (int j = 0; j < 6; ++j)
                    std::cout << ',' << torques[j];
                tool->EmptyAccumulator(load);
            }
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
