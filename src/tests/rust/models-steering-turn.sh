#!/usr/bin/env bash
# Usage: bash models-steering-turn.sh BUILD OUT
# Builds Sedan_Vehicle, CityBus_Vehicle and HMMWV_VehicleFull from the chrono_models/vehicle sources on a fixed
# chassis without gravity (NSC, default correction clamp of 0.6 m/s) and writes OUT/turn.csv, without header, with
# 17 significant digits: variant, steering input, then the yaw [rad] about Z of the front left and right spindles
# after the input is held for 1 s in steps of 1 ms, on a new vehicle for each input (0, 0.2, -0.2, 1, -1).
# Positive yaw turns left. Variants: 0 Sedan_RackPinion, 1 CityBus_RotaryArm, 2 HMMWV_PitmanArm,
# 3 HMMWV_PitmanArmShafts (compliant column), 4 HMMWV_RackPinion. This is rust/tests/models-steering-turn.csv.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-steering-turn.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <functional>
#include <memory>
#include "chrono_models/vehicle/sedan/Sedan_Vehicle.h"
#include "chrono_models/vehicle/citybus/CityBus_Vehicle.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.h"
using namespace chrono;
using namespace chrono::vehicle;
using Make = std::function<std::unique_ptr<ChWheeledVehicle>()>;
// A new vehicle for each input: hold it 1 s and print the yaw of both front spindles.
static void run(int variant, const Make& make) {
    for (double s : {0.0, 0.2, -0.2, 1.0, -1.0}) {
        auto v = make();
        v->GetSystem()->SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        v->Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
        DriverInputs in;
        in.m_steering = s;
        for (int i = 0; i < 1000; i++) {
            v->Synchronize(v->GetSystem()->GetChTime(), in);
            v->Advance(1e-3);
        }
        auto yaw = [&](VehicleSide side) {
            ChVector3d x = v->GetSpindleRot(0, side).Rotate(ChVector3d(1, 0, 0));
            return std::atan2(x.y(), x.x());
        };
        std::printf("%d,%.17g,%.17g,%.17g\n", variant, s, yaw(LEFT), yaw(RIGHT));
    }
}
int main() {
    const auto nsc = ChContactMethod::NSC;
    const auto none = CollisionType::NONE;
    run(0, [&] { return std::make_unique<sedan::Sedan_Vehicle>(true, BrakeType::SIMPLE, nsc, none); });
    run(1, [&] { return std::make_unique<citybus::CityBus_Vehicle>(true, BrakeType::SIMPLE, nsc, none); });
    int variant = 2;
    for (auto steering : {SteeringTypeWV::PITMAN_ARM, SteeringTypeWV::PITMAN_ARM_SHAFTS, SteeringTypeWV::RACK_PINION})
        run(variant++, [&] {
            return std::make_unique<hmmwv::HMMWV_VehicleFull>(true, DrivelineTypeWV::AWD, BrakeType::SIMPLE, steering,
                                                              false, false, nsc, none);
        });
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
"$tmp/turn" | grep -v '^Loaded' > "$out/turn.csv"
