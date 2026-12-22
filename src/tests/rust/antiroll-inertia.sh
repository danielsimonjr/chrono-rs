#!/usr/bin/env bash
# Usage: bash src/tests/rust/antiroll-inertia.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChAntirollBarRSD (generic AntirollBarRSD.json)
# of data/vehicle/generic/vehicle/Vehicle_DoubleWishbones_ARB.json, after
# ChWheeledVehicle::InitializeInertiaProperties and UpdateInertiaProperties
# (the chassis transform first). One row per chassis pose:
#   pose, chassis reference position xyz and rotation wxyz, bar location in
#   the chassis reference frame xyz, mass, COM xyz in the bar frame, inertia
#   about the COM in the bar frame (row-major, 9 values),
#   left and right arm positions xyz.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/antiroll.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <string>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/antirollbar/ChAntirollBarRSD.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Vehicle : public WheeledVehicle {
    using WheeledVehicle::WheeledVehicle;
    void Inertia() {
        InitializeInertiaProperties();
        UpdateInertiaProperties();
    }
};

struct Bar : public ChAntirollBarRSD {
    static const ChVector3d& Arm(const ChAntirollBar& bar, int side) {
        const auto& b = static_cast<const Bar&>(bar);
        return (side == 0 ? b.m_arm_left : b.m_arm_right)->GetPos();
    }
    static const ChVector3d& Location(const ChAntirollBar& bar) { return static_cast<const Bar&>(bar).m_rel_loc; }
};

static void W(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios::failbit);  // the JSON readers print the file names
    std::cout << std::setprecision(17);
    const ChCoordsys<> poses[3] = {
        {ChVector3d(0, 0, 0.5), QUNIT},
        {ChVector3d(5, -2, 1), QuatFromAngleZ(0.6)},
        {ChVector3d(-3, 4, 0.5), QuatFromAngleAxis(1.2, ChVector3d(1, 2, -3).GetNormalized())},
    };
    for (int p = 0; p < 3; ++p) {
        ChSystemNSC sys;
        Vehicle vehicle(&sys, GetVehicleDataFile("generic/vehicle/Vehicle_DoubleWishbones_ARB.json"));
        vehicle.Initialize(poses[p]);
        vehicle.Inertia();
        const auto& bar = *vehicle.GetAxle(0)->m_antirollbar;
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        std::cout.clear();
        std::cout << p;
        W(ref.GetPos());
        const auto& q = ref.GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        W(Bar::Location(bar));
        std::cout << ',' << bar.GetMass();
        W(bar.GetCOMFrame().GetPos());
        const auto& J = bar.GetInertia();
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                std::cout << ',' << J(i, j);
        W(Bar::Arm(bar, 0));
        W(Bar::Arm(bar, 1));
        std::cout << '\n';
        std::cout.setstate(std::ios::failbit);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$root/src/chrono_thirdparty" -I"$build" -isystem "$eigen" "$out/antiroll.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/antiroll"
"$out/antiroll" "$root/data" > "$out/cpp.csv"
