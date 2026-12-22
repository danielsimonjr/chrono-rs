#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-balancer-inertia.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChBalancer (Balancer JSON) on an FMTV
# RigidChassis, one row per placement, after InitializeInertiaProperties and
# UpdateInertiaProperties:
#   spec, pose, forward speed, subsystem mass, COM xyz in the subsystem frame,
#   inertia about the COM in the subsystem frame (row-major, 9 values).
# The placements are those of vehicle-balancer.sh. As in
# ChWheeledVehicle::UpdateInertiaProperties, the chassis transform is updated
# first: the balancer frame is the chassis reference frame moved to the
# balancer location.
# Spec 0 is data/vehicle/mtv/chassis/MTV_Balancer.json; spec 1 has the pin
# offset and skewed as in BALANCER_SKEWED of rust/tests/vehicle_balancer.rs.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/skewed.json" <<'JSON'
{
    "Name": "Skewed Balancer",
    "Type": "Subchassis",
    "Template": "Balancer",
    "Beam": {
        "Mass": 50,
        "COM": [ 0.05, 0.529, 0.02 ],
        "Inertia": [ 0.052, 8.177, 8.208 ],
        "Size": [ 1.4, 0.1, 0.05 ],
        "Pin Location": [ 0.1, 0.55, -0.05 ],
        "Pin Direction": [ 1, 2, 0.5 ]
    },
    "Maximum Pitch": 0.25
}
JSON
cat > "$out/balancer.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/subchassis/Balancer.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Peek : public Balancer {
    using Balancer::Balancer;
    void Inertia() {
        InitializeInertiaProperties();
        UpdateInertiaProperties();
    }
};

struct Chassis : public RigidChassis {
    using RigidChassis::RigidChassis;
    void Inertia() { UpdateInertiaProperties(); }
};

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    std::cout.setstate(std::ios::failbit);  // the JSON readers print the file names
    std::cout << std::setprecision(17);
    const std::string specs[2] = {GetVehicleDataFile("mtv/chassis/MTV_Balancer.json"), std::string(argv[1]) + "/skewed.json"};
    const ChCoordsys<> poses[3] = {
        {ChVector3d(0, 0, 0), QUNIT},
        {ChVector3d(5, -2, 1), QuatFromAngleZ(0.6)},
        {ChVector3d(-3, 4, 0.5), QuatFromAngleAxis(1.2, ChVector3d(1, 2, -3).GetNormalized())},
    };
    const ChVector3d location(-4.1, 0, 0.26);
    for (int s = 0; s < 2; ++s) {
        for (int p = 0; p < 3; ++p) {
            for (double speed : {0.0, 3.0}) {
                ChSystemNSC sys;
                WheeledVehicle vehicle(&sys, GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle.json"));
                auto chassis = chrono_types::make_shared<Chassis>(GetVehicleDataFile("mtv/chassis/FMTV_Chassis.json"));
                chassis->Initialize(&vehicle, poses[p], speed);
                auto balancer = chrono_types::make_shared<Peek>(specs[s]);
                balancer->Initialize(chassis, location);
                chassis->Inertia();
                balancer->Inertia();
                std::cout.clear();
                const auto& com = balancer->GetCOMFrame().GetPos();
                const auto& J = balancer->GetInertia();
                std::cout << s << ',' << p << ',' << speed << ',' << balancer->GetMass() << ',' << com.x() << ','
                          << com.y() << ',' << com.z();
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        std::cout << ',' << J(i, j);
                std::cout << '\n';
                std::cout.setstate(std::ios::failbit);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$root/src/chrono_thirdparty" -I"$build" -isystem "$eigen" "$out/balancer.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/balancer"
"$out/balancer" "$out" "$root/data" > "$out/cpp.csv"
