#!/usr/bin/env bash
# Run the compiled C++ tire reader and writer between two Wasm checkpoint restores.
# Usage: bash src/tests/rust/tire-checkpoint-exchange.sh BUILD WASM
set -euo pipefail
build=$(realpath "${1:?Provide a shared build with Chrono_vehicle}")
wasm=$(realpath "${2:?Provide chrono_rs.wasm}")
repo=$(cd "$(dirname "$0")/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-exchange.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat >"$tmp/main.cpp" <<'CPP'
#include <filesystem>
#include <stdexcept>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ANCFTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ReissnerTire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"

using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    if (argc != 6)
        return 2;
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    ChSystemSMC sys;
    auto spindle = chrono_types::make_shared<ChSpindle>();
    spindle->SetPos(ChVector3d(0.4, 0.2, 0.4963));
    sys.AddBody(spindle);
    auto wheel = chrono_types::make_shared<vehicle::Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    wheel->Initialize(nullptr, spindle, LEFT);
    std::shared_ptr<ChFEATire> tire;
    if (std::stoi(argv[2]) < 2)
        tire = chrono_types::make_shared<ANCFTire>(std::string(argv[3]));
    else
        tire = chrono_types::make_shared<ReissnerTire>(std::string(argv[3]));
    // Match the zero-based pressure setting of vehicle_cosim_flexible_tire.mjs.
    const bool pressure = std::stoi(argv[2]) != 4;
    tire->EnablePressure(pressure);
    tire->Initialize(wheel);
    if (tire->IsPressureEnabled() != pressure)
        return 3;
    sys.Setup();
    sys.Update();
    tire->ReadCheckpoint(ChCheckpoint::Format::ASCII, argv[4]);
    spindle->SetChTime(0.001);
    // An error opening the file must propagate through the tire API, including after a successful restore.
    if (std::stoi(argv[2]) == 0) {
        const auto dir = std::filesystem::path(argv[5]).parent_path();
        const auto missing = dir / "missing" / "checkpoint.txt";
        for (const auto& path : {dir, missing}) {
            try {
                tire->WriteCheckpoint(ChCheckpoint::Format::ASCII, path.string());
                return 4;
            } catch (const std::runtime_error& error) {
                if (std::string(error.what()).find(path.string()) == std::string::npos)
                    throw;
            }
        }
        if (std::filesystem::exists(missing))
            return 5;
    }
    tire->WriteCheckpoint(ChCheckpoint::Format::ASCII, argv[5]);
}
CPP
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
"${CXX:-$compiler}" -std=c++17 -DNDEBUG -fno-access-control -DEIGEN_DONT_PARALLELIZE "${arch[@]}" \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -I"$build" -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/exchange"
node "$repo/rust/tests/vehicle_cosim_flexible_tire.mjs" "$wasm" --exchange "$tmp/exchange" "$root" "$tmp"
