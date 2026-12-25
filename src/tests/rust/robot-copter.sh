#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-copter.sh BUILD OUT (shared Chrono_core and ChronoModels_robot)
# Headerless cpp.csv from the real Little_Hexy (Copter<6>) with a PSOR solver of 2000 sweeps, gravity along -z,
# linear drag, a ground temperature of 290 K and an initial altitude of 100 m.
#   kind 0, one row per body (chassis, then six propellers): 0, index, mass, position xyz, rotation wxyz, principal inertia xyz.
#   kind 1, one row per propeller motor: 1, index, world frame position xyz and rotation wxyz.
#   kind 2, one row per step of 1/256 s: 2, step, time, six propeller rotation fractions, six thrusts, six back torques,
#     six motor speeds (rad/s), altitude, temperature, pressure, air density, drag force magnitude, chassis position xyz,
#     rotation wxyz, velocity xyz and angular velocity xyz. Commands change at steps 1, 40, 60, 100, 140, 180 and 200.
#   kind 3, the getters: 3, 0, drag coefficient, drag surface, ground pressure, ground density, initial altitude, ground
#     temperature, for a new copter and after the setters (row 1; SetGroundAirDensity(1.1) keeps 1.225, Copter.h:95).
#   kind 4, one row per body after each of three RotateCopter calls on a new copter: 4, call, index, position xyz,
#     rotation wxyz.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/copter.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/copters/Little_Hexy.h"

using namespace chrono;

// Reads the protected state of the copter.
struct Probe : copter::Little_Hexy {
    using Little_Hexy::Little_Hexy;
    double Rate(int i) const { return motors[i]->GetMotorAngleDt(); }
    double Thrust(int i) const { return thrusts[i]->GetForceMagnitude(); }
    double Torque(int i) const { return backtorques[i]->GetForceMagnitude(); }
    double Fraction(int i) const { return u_p[i]; }
    double Drag() const { return lin_drag->GetForceMagnitude(); }
    ChCoordsys<> MotorFrame(int i) const {
        auto b = std::static_pointer_cast<ChBody>(props[i]);
        return (b->GetFrameCOMToAbs() * motors[i]->GetFrame1Rel()).GetCoordsys();
    }
};

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    Probe hexy(sys, ChVector3d(0.25, -0.5, 3));
    hexy.SetLinearDragCoeff(0.5);
    hexy.SetLinearDragSurf(0.4);
    hexy.SetInitAltitude(100);
    hexy.SetGroundTemperature(290);
    hexy.SetTemperature(290);
    auto chassis = hexy.GetChassis();
    const auto props = hexy.GetProps();
    auto body = [&](int i, const std::shared_ptr<ChBody>& b) {
        std::cout << "0," << i << ',' << b->GetMass();
        Put(b->GetPos());
        Put(b->GetRot());
        Put(b->GetInertiaXX());
        std::cout << '\n';
    };
    body(0, chassis);
    for (int i = 0; i < 6; ++i)
        body(i + 1, props[i]);
    for (int i = 0; i < 6; ++i) {
        std::cout << "1," << i;
        auto f = hexy.MotorFrame(i);
        Put(f.pos);
        Put(f.rot);
        std::cout << '\n';
    }
    const double dt = 1.0 / 256;
    for (int i = 1; i <= 240; ++i) {
        if (i == 1)
            hexy.Throttle(0.5);
        if (i == 40)
            hexy.Throttle(0.125);
        if (i == 60)
            hexy.Yaw_Left(0.0625);
        if (i == 100)
            hexy.Pitch_Up(0.125);
        if (i == 140)
            hexy.Roll_Right(0.25);
        if (i == 180) {
            double u[6] = {1.5, -1.5, 0.5, -0.25, 0, 0.75};
            hexy.ControlAbsolute(u);
        }
        if (i == 200) {
            double u[6] = {0.75, 0.75, 0.75, 0.75, 0.75, 0.75};
            hexy.ControlIncremental(u);
        }
        hexy.Update(dt);
        sys.DoStepDynamics(dt);
        std::cout << "2," << i << ',' << sys.GetChTime();
        for (int k = 0; k < 6; ++k) std::cout << ',' << hexy.Fraction(k);
        for (int k = 0; k < 6; ++k) std::cout << ',' << hexy.Thrust(k);
        for (int k = 0; k < 6; ++k) std::cout << ',' << hexy.Torque(k);
        for (int k = 0; k < 6; ++k) std::cout << ',' << hexy.Rate(k);
        std::cout << ',' << hexy.GetAltitude() << ',' << hexy.GetTemperature() << ',' << hexy.GetAirPressure() << ','
                  << hexy.GetAirDensity() << ',' << hexy.Drag();
        Put(chassis->GetPos());
        Put(chassis->GetRot());
        Put(chassis->GetPosDt());
        Put(chassis->GetAngVelParent());
        std::cout << '\n';
    }
    ChSystemNSC other;
    Probe still(other, ChVector3d(0.25, -0.5, 3));
    auto getters = [&](int row) {
        std::cout << "3," << row << ',' << still.GetLinearDragCoeff() << ',' << still.GetLinearDragSurf() << ','
                  << still.GetGroundAirPressure() << ',' << still.GetGroundAirDensity() << ',' << still.GetInitAltitude()
                  << ',' << still.GetGroundTemperature() << '\n';
    };
    getters(0);
    still.SetLinearDragCoeff(0.75);
    still.SetLinearDragSurf(0.375);
    still.SetGroundPressure(99000);
    still.SetGroundAirDensity(1.1);
    still.SetInitAltitude(250);
    still.SetGroundTemperature(281);
    getters(1);
    const ChQuaternion<> turns[3] = {QuatFromAngleZ(0.7), QuatFromAngleX(-1.1), QuatFromAngleAxis(2.5, ChVector3d(1, 2, -2) / 3)};
    for (int call = 0; call < 3; ++call) {
        ChMatrix33<> A(turns[call]);
        still.RotateCopter(A);
        for (int i = 0; i <= 6; ++i) {
            auto b = i ? still.GetProps()[i - 1] : still.GetChassis();
            std::cout << "4," << call << ',' << i;
            Put(b->GetPos());
            Put(b->GetRot());
            std::cout << '\n';
        }
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/copter.cpp" "$root/src/chrono_models/robot/copters/Little_Hexy.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/copter"
"$out/copter" > "$out/cpp.csv"
