#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-balancer-stop.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChBalancer (MTV_Balancer.json) on a fixed
# FMTV RigidChassis: the left beam starts with a pitch rate of +2 rad/s
# (scene 0) or -3 rad/s (scene 1) and stops at the LimitRz of its revolute
# joint (0.14 rad). One row per step of 1/256 s:
#   scene, step, beam rotation wxyz, angular velocity xyz, position xyz.
# ChSystemNSC with 100 PSOR iterations and a recovery speed of 0.6 m/s.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/stop.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/subchassis/Balancer.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Peek : public Balancer {
    using Balancer::Balancer;
    std::shared_ptr<ChLinkLock> Link(int side) const {
        return std::static_pointer_cast<ChLinkLock>(m_balancer_joint[side]->GetAsLink());
    }
};

static void W(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}
static void W(const ChQuaternion<>& q) {
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    std::cout.setstate(std::ios::failbit);
    std::cout << std::setprecision(17);
    const double dt = 1.0 / 256;
    for (int scene = 0; scene < 2; ++scene) {
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.GetSolver()->AsIterative()->SetMaxIterations(100);
        sys.SetMaxPenetrationRecoverySpeed(0.6);
        WheeledVehicle vehicle(&sys, GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle.json"));
        auto chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("mtv/chassis/FMTV_Chassis.json"));
        chassis->Initialize(&vehicle, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 0.0);
        chassis->GetBody()->SetFixed(true);
        auto balancer = chrono_types::make_shared<Peek>(GetVehicleDataFile("mtv/chassis/MTV_Balancer.json"));
        balancer->Initialize(chassis, ChVector3d(-4.1, 0, 0.26));
        std::cout.clear();
        auto beam = balancer->GetBeam(LEFT);
        beam->SetAngVelParent(ChVector3d(0, scene == 0 ? 2.0 : -3.0, 0));
        for (int step = 1; step <= 64; ++step) {
            sys.DoStepDynamics(dt);
            std::cout << scene << ',' << step;
            W(beam->GetRot());
            W(beam->GetAngVelParent());
            W(beam->GetPos());
            std::cout << '\n';
        }
        std::cout.setstate(std::ios::failbit);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$root/src/chrono_thirdparty" -I"$build" -isystem "$eigen" "$out/stop.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/stop"
"$out/stop" "$out" "$root/data" > "$out/cpp.csv"
