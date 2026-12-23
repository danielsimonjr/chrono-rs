#!/usr/bin/env bash
# Usage: bash rigid-chassis.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Read every RigidChassis and RigidChassisRear file of data/vehicle with the real classes and print the values that
# the classes keep for the body and its mounts. The getters of the body are protected and are read with
# -fno-access-control.
# Headerless cpp.csv, one row per file, in the order of rust/tests/rigid_chassis.rs:
#   file index, rear flag, GetBodyMass, GetBodyCOMFrame position xyz, GetBodyInertia (9, row major),
#   GetLocalDriverCoordsys position xyz and rotation (e0 e1 e2 e3; the identity for a rear chassis),
#   GetLocalPosRearConnector xyz, GetLocalPosFrontConnector xyz (zero for a front chassis).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
files=$(sed -n 's/^    "\(.*\.json\)",$/\1/p' "$repo/rust/tests/rigid_chassis.rs")
cat > "$out/chassis.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"

using namespace chrono;
using namespace chrono::vehicle;

static void V(std::ostream& o, const ChVector3d& v) { o << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    for (int i = 3; i < argc; i++) {
        const std::string file = GetVehicleDataFile(argv[i]);
        std::ifstream f(file);
        std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        const bool rear = text.find("RigidChassisRear") != std::string::npos;
        std::shared_ptr<ChChassis> front;
        std::shared_ptr<ChChassisRear> back;
        double mass;
        ChFrame<> com;
        ChMatrix33<> inertia;
        ChCoordsys<> driver;
        ChVector3d rear_c, front_c(0, 0, 0);
        if (rear) {
            auto c = std::make_shared<RigidChassisRear>(file);
            mass = c->GetBodyMass(); com = c->GetBodyCOMFrame(); inertia = c->GetBodyInertia();
            driver = c->GetLocalDriverCoordsys(); rear_c = c->GetLocalPosRearConnector();
            front_c = c->GetLocalPosFrontConnector();
        } else {
            auto c = std::make_shared<RigidChassis>(file);
            mass = c->GetBodyMass(); com = c->GetBodyCOMFrame(); inertia = c->GetBodyInertia();
            driver = c->GetLocalDriverCoordsys(); rear_c = c->GetLocalPosRearConnector();
        }
        csv << i - 3 << ',' << int(rear) << ',' << mass;
        V(csv, com.GetPos());
        for (int r = 0; r < 3; r++)
            for (int k = 0; k < 3; k++)
                csv << ',' << inertia(r, k);
        V(csv, driver.pos);
        csv << ',' << driver.rot.e0() << ',' << driver.rot.e1() << ',' << driver.rot.e2() << ',' << driver.rot.e3();
        V(csv, rear_c);
        V(csv, front_c);
        csv << '\n';
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fno-access-control $abi -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$here" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" \
    "$out/chassis.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core \
    -o "$out/chassis"
# shellcheck disable=SC2086
"$out/chassis" "$out/cpp.csv" "$repo/data" $files > "$out/log.txt" 2>&1
