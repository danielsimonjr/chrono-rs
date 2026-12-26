#!/usr/bin/env bash
# Usage: bash wheeled-input-lag.sh BUILD OUT
# The inputs that a compiled ChWheeledVehicle applies one step late in a system without contacts: the rack
# (ChRackPinion::Synchronize sets a ChFunctionConst that ChLinkLockLinActuator reads in its next Update) and the
# external loads of the chassis (ChChassis::Synchronize sets a ChLoadBodyForce that ChLoadBase::Update evaluates).
# ChSystem::AdvanceDynamics updates at the start of a step only in an NSC system with contacts (ChSystem.cpp:1661-1672).
# The JSON HMMWV (HMMWV_Vehicle.json with HMMWV_RackPinion.json in place of its Pitman arm) without a powertrain and
# without tires falls freely from (0, 0, 5) m, every body at 20 m/s, in 30 steps of 1 ms with 4096 Barzilai-Borwein iterations and SetAerodynamicDrag(0.6, 50, 1.2).
# Steering 0 for three steps, 0.4 for eight, -0.2 for the others. From step 15 a second load is added: ExternalForceTorque
# with the force (0, 1e4 i, 0) N at (1, 0, 0.3) m and the torque (0, 0, 400 i) N m in step i.
#   variant 0: as compiled; variant 1: ChSystem::Update between Synchronize and Advance, so that no input is late.
# OUT/input-lag.csv, headerless, 17 significant digits, a row before each step and one after the last: variant, step,
# rack position and speed relative to the chassis along the chassis Y axis, chassis COM position xyz, COM velocity xyz,
# angular velocity xyz in body axes.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-input-lag.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChRackPinion.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static int current = 0;

class TestLoad : public ChChassis::ExternalForceTorque {
  public:
    TestLoad() : ExternalForceTorque("test") {}
    virtual void Update(double, const ChChassis&, ChVector3d& force, ChVector3d& point, ChVector3d& torque) override {
        force = ChVector3d(0, 1e4 * current, 0);
        point = ChVector3d(1, 0, 0.3);
        torque = ChVector3d(0, 0, 400 * current);
    }
};

static void Run(int variant, const std::string& file) {
    WheeledVehicle vehicle(file, ChContactMethod::NSC, false, false);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 5), QUNIT), 20);
    for (auto& body : vehicle.GetSystem()->GetBodies())
        body->SetLinVel(ChVector3d(20, 0, 0));
    vehicle.GetChassis()->SetAerodynamicDrag(0.6, 50, 1.2);
    auto sys = vehicle.GetSystem();
    sys->GetSolver()->AsIterative()->SetMaxIterations(4096);
    auto chassis = vehicle.GetChassisBody();
    auto rack = vehicle.GetSteering(0)->GetSteeringLink();
    DriverInputs in;
    in.m_throttle = in.m_braking = in.m_clutch = in.m_steering = 0;
    for (current = 0; current <= 30; current++) {
        auto y = chassis->TransformDirectionLocalToParent(ChVector3d(0, 1, 0));
        auto d = rack->GetPos() - chassis->GetPos();
        auto w = chassis->GetAngVelParent();
        auto local = chassis->GetAngVelLocal();
        auto x = chassis->GetPos();
        auto v = chassis->GetPosDt();
        std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", variant, current, d.Dot(y),
                    (rack->GetPosDt() - v - w.Cross(d)).Dot(y), x.x(), x.y(), x.z(), v.x(), v.y(), v.z(), local.x(), local.y(),
                    local.z());
        if (current == 30)
            break;
        if (current == 15)
            vehicle.GetChassis()->AddExternalForceTorque(chrono_types::make_shared<TestLoad>());
        in.m_steering = current < 3 ? 0 : current < 11 ? 0.4 : -0.2;
        // The Synchronize of the vehicle without its tires, which this vehicle does not have.
        double t = sys->GetChTime();
        vehicle.GetChassis()->Synchronize(t);
        vehicle.GetSteering(0)->Synchronize(t, in);
        if (variant == 1)
            sys->Update(t, UpdateFlags::UPDATE_ALL);
        sys->DoStepDynamics(1e-3);
    }
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    Run(0, argv[2]);
    Run(1, argv[2]);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/lag"
sed s/HMMWV_PitmanArm/HMMWV_RackPinion/ "$root/data/vehicle/hmmwv/vehicle/HMMWV_Vehicle.json" > "$tmp/vehicle.json"
"$tmp/lag" "$root" "$tmp/vehicle.json" | grep -v '^Loaded' > "$out/input-lag.csv"
