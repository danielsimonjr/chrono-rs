#!/usr/bin/env bash
# Usage: bash models-steering-turn.sh BUILD
# Builds Sedan_Vehicle, CityBus_Vehicle and HMMWV_VehicleFull (Pitman arm, Pitman arm shafts with a compliant
# column, rack and pinion) from the chrono_models/vehicle sources on a fixed chassis without gravity, and prints
# for steering inputs 0.2, -0.2, 1 and -1, held for 1 s each in that order with steps of 1 ms, the yaw [rad] about
# Z of the front left and right spindles: name,input,left,right. Positive yaw is a left turn. The means at +-0.2
# are the reference values of rust/tests/models_parts.mjs. At full input the Sedan left tie rod passes dead
# center, and the values depend on the order of the inputs.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-steering-turn.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include "chrono_models/vehicle/sedan/Sedan_Vehicle.h"
#include "chrono_models/vehicle/citybus/CityBus_Vehicle.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.h"
using namespace chrono;
using namespace chrono::vehicle;
static void run(const char* name, ChWheeledVehicle& v) {
    v.GetSystem()->SetGravitationalAcceleration(ChVector3d(0, 0, 0));
    v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
    for (double s : {0.2, -0.2, 1.0, -1.0}) {
        DriverInputs in;
        in.m_steering = s;
        for (int i = 0; i < 1000; i++) {
            v.Synchronize(v.GetSystem()->GetChTime(), in);
            v.Advance(1e-3);
        }
        auto yaw = [&](VehicleSide side) {
            ChVector3d x = v.GetSpindleRot(0, side).Rotate(ChVector3d(1, 0, 0));
            return std::atan2(x.y(), x.x());
        };
        std::printf("%s,%g,%.17g,%.17g\n", name, s, yaw(LEFT), yaw(RIGHT));
    }
}
int main() {
    { sedan::Sedan_Vehicle v(true, BrakeType::SIMPLE, ChContactMethod::NSC, CollisionType::NONE); run("Sedan_RackPinion", v); }
    { citybus::CityBus_Vehicle v(true, BrakeType::SIMPLE, ChContactMethod::NSC, CollisionType::NONE); run("CityBus_RotaryArm", v); }
    { hmmwv::HMMWV_VehicleFull v(true, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, false, false, ChContactMethod::NSC, CollisionType::NONE); run("HMMWV_PitmanArm", v); }
    { hmmwv::HMMWV_VehicleFull v(true, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM_SHAFTS, false, false, ChContactMethod::NSC, CollisionType::NONE); run("HMMWV_PitmanArmShafts", v); }
    { hmmwv::HMMWV_VehicleFull v(true, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::RACK_PINION, false, false, ChContactMethod::NSC, CollisionType::NONE); run("HMMWV_RackPinion", v); }
}
CPP
m="$root/src/chrono_models/vehicle"
sources=("$tmp/main.cpp" "$m"/hmmwv/HMMWV_VehicleFull.cpp "$m"/hmmwv/HMMWV_Chassis.cpp "$m"/hmmwv/HMMWV_Wheel.cpp
    "$m"/hmmwv/brake/*.cpp "$m"/hmmwv/driveline/*.cpp "$m"/hmmwv/steering/*.cpp "$m"/hmmwv/suspension/HMMWV_DoubleWishbone.cpp)
for f in "$m"/sedan/*.cpp "$m"/citybus/*.cpp; do
    case $(basename "$f") in *Tire*|*Engine*|*Transmission*|*AIDriver*|Sedan.cpp|CityBus.cpp) ;; *) sources+=("$f") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/turn"
"$tmp/turn" | grep -v '^Loaded'
