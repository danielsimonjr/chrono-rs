#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-balancer.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChBalancer (Balancer JSON) on an FMTV
# RigidChassis, one row per beam:
#   spec, pose, forward speed, side (0 left, 1 right), chassis position xyz and
#   rotation wxyz, beam position xyz, rotation wxyz, velocity xyz, angular
#   velocity xyz, mass, inertia xx yy zz, hinge position xyz, hinge rotation
#   wxyz (absolute frame of the revolute joint), rotation limit min and max.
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
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChSystemNSC.h"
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
                auto chassis = chrono_types::make_shared<RigidChassis>(GetVehicleDataFile("mtv/chassis/FMTV_Chassis.json"));
                chassis->Initialize(&vehicle, poses[p], speed);
                auto balancer = chrono_types::make_shared<Peek>(specs[s]);
                balancer->Initialize(chassis, location);
                std::cout.clear();
                for (int side = 0; side < 2; ++side) {
                    auto beam = balancer->GetBeam(side == 0 ? LEFT : RIGHT);
                    auto link = balancer->Link(side);
                    auto ref = chassis->GetBody()->GetFrameRefToAbs();
                    std::cout << s << ',' << p << ',' << speed << ',' << side;
                    W(ref.GetPos());
                    W(ref.GetRot());
                    W(beam->GetPos());
                    W(beam->GetRot());
                    W(beam->GetPosDt());
                    W(beam->GetAngVelParent());
                    std::cout << ',' << beam->GetMass();
                    W(beam->GetInertiaXX());
                    auto frame = link->GetMarker2()->GetAbsFrame();
                    W(frame.GetPos());
                    W(frame.GetRot());
                    std::cout << ',' << link->LimitRz().GetMin() << ',' << link->LimitRz().GetMax() << '\n';
                }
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
