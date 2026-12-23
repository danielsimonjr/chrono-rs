#!/usr/bin/env bash
# Usage: bash models-vehicles.sh BUILD OUT
# Builds the wheeled vehicle classes of chrono_models/vehicle whose parts are
# all in the model tables (CityBus_Vehicle, HMMWV_VehicleFull,
# HMMWV_VehicleReduced, mrole_VehicleReduced and UAZBUS_Vehicle, with the
# constructor arguments of each variant below), initializes each one at the
# origin, and writes into OUT:
#  - models.tsv: one WheeledVehicle description per variant (see models-doc.h
#    for the columns), read from the vehicle object after Initialize: each
#    "Input File" is the class name of the part (C++ type of the subsystem,
#    without its namespace), which names its description in the other tables;
#    suspension and steering locations, wheel separation of dual wheels,
#    wheelbase, turning radius, steering angle and the driven axles come from
#    the object. This is rust/src/vehicle_models/vehicles.tsv.
#    UAZBUS_Vehicle drives the rear axle twice (UAZBUS_Vehicle.cpp:127); its
#    description drives axles 0 and 1, the documented default. It also puts
#    the front brake classes on the rear axle (UAZBUS_Vehicle.cpp:89-90,
#    95-96); the description has UAZBUS_BrakeSimpleRear or
#    UAZBUS_BrakeShaftsRear there, as UAZBUS_SAEVehicle does, and
#    vehicle_models::wheeled_json gives the compiled brakes with
#    compiled_quirks.
#  - vehicles.csv: per variant: variant, total mass of the bodies of the
#    system [kg], wheelbase [m], minimum turning radius [m], maximum steering
#    angle [rad], number of axles, position xyz [m] of the steering link body
#    after Initialize, and the driven axle indexes as compiled (-1 for none).
#  - vehicles-wheels.csv: per wheel: variant, axle, wheel (0 left, 1 right, 2
#    outer left, 3 outer right), spindle position xyz [m] of its side, wheel
#    position xyz [m], kind of the brake of its side as compiled (0 simple, 1
#    shafts) and its maximum torque [N.m].
# Variants:
#   0 CityBus_Vehicle, simple brakes
#   1 HMMWV_VehicleFull, AWD, simple brakes, Pitman arm
#   2 HMMWV_VehicleFull, RWD, shaft brakes, rack and pinion
#   3 HMMWV_VehicleReduced, AWD, simple brakes, rack and pinion
#   4 mrole_VehicleReduced, AWD, simple brakes
#   5 UAZBUS_Vehicle, simple brakes
#   6 UAZBUS_Vehicle, shaft brakes
# The HMMWV double wishbones are built without tierod bodies, as in the
# table. The part names given to a mirrored class (HMMWV_BrakeSimple) are
# those of the tables.
# The build needs Chrono_vehicle; the model sources are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-vehicles.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cxxabi.h>
#include <cmath>
#include <fstream>
#include <algorithm>
#include <iomanip>
#include <iostream>
#include <memory>
#include <typeinfo>
#include "models-doc.h"

#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_models/vehicle/citybus/CityBus_Vehicle.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_VehicleFull.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_VehicleReduced.h"
#include "chrono_models/vehicle/mrole/mrole_VehicleReduced.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// Class name of a part, without its namespace.
template <class P>
static std::string cls(const std::shared_ptr<P>& p) {
    if (!p)
        throw std::runtime_error("missing part");
    int status = 0;
    const auto& part = *p;
    std::unique_ptr<char, void (*)(void*)> name(abi::__cxa_demangle(typeid(part).name(), nullptr, nullptr, &status),
                                               std::free);
    if (status != 0)
        throw std::runtime_error("demangle failed");
    std::string s = name.get();
    return s.substr(s.rfind(':') + 1);
}

// Whether a link of the system joins the steering link to a body of the named
// suspension (whose bodies take its name as prefix): the steering index of the
// axle, which ChAxle does not keep.
static bool steered(ChSystem& sys, const ChSteering& steering, const std::string& suspension) {
    const ChBody* link = steering.GetSteeringLink().get();
    auto in = [&](ChBodyFrame* f) {
        auto* b = dynamic_cast<ChBody*>(f);
        return b && b != link && b->GetName().rfind(suspension + "_", 0) == 0;
    };
    for (const auto& l : sys.GetLinks()) {
        auto* c = dynamic_cast<ChLink*>(l.get());
        if (c && ((c->GetBody1() == link && in(c->GetBody2())) || (c->GetBody2() == link && in(c->GetBody1()))))
            return true;
    }
    return false;
}

static void push(std::ostream& o, const ChVector3d& x) {
    o << ',' << x.x() << ',' << x.y() << ',' << x.z();
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/vehicles.csv"), wheels(dir + "/vehicles-wheels.csv");
    for (auto* o : {&csv, &wheels})
        *o << std::setprecision(17);
    int variant = 0;
    auto record = [&](const std::string& vehicle, const std::string& name, ChWheeledVehicle& v) {
        v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT));
        Doc d;
        modeldoc::header(d, vehicle, name, "Vehicle", "WheeledVehicle");
        d.s("Chassis|Input File", cls(v.GetChassis()));
        const auto& axles = v.GetAxles();
        const auto& steerings = v.GetSteerings();
        for (size_t i = 0; i < axles.size(); i++) {
            const auto& a = axles[i];
            const std::string k = "Axles[" + std::to_string(i) + "]|";
            d.s(k + "Suspension Input File", cls(a->m_suspension));
            d.v3(k + "Suspension Location", a->m_suspension->GetRelPosition());
            for (size_t s = 0; s < steerings.size(); s++)
                if (steered(*v.GetSystem(), *steerings[s], a->m_suspension->GetName()))
                    d.n(k + "Steering Index", (double)s);
            const auto& w = a->GetWheels();
            if (w.size() == 4) {
                d.n(k + "Wheel Separation", w[2]->m_offset - w[0]->m_offset);
                d.s(k + "Left Inside Wheel Input File", cls(w[0]));
                d.s(k + "Right Inside Wheel Input File", cls(w[1]));
                d.s(k + "Left Outside Wheel Input File", cls(w[2]));
                d.s(k + "Right Outside Wheel Input File", cls(w[3]));
            } else {
                d.s(k + "Left Wheel Input File", cls(w[0]));
                d.s(k + "Right Wheel Input File", cls(w[1]));
            }
            std::string brakes[2] = {cls(a->m_brake_left), cls(a->m_brake_right)};
            // UAZBUS_Vehicle.cpp:89-90 and 95-96 put the front brake classes
            // (1600 N.m) on the rear axle, where UAZBUS_SAEVehicle has the rear
            // classes (1500 N.m). The description holds the rear classes, the
            // documented default; vehicle_models::wheeled_json gives the
            // compiled brakes with compiled_quirks.
            for (auto& b : brakes)
                if (i == 1 && b.rfind("UAZBUS_Brake", 0) == 0 && b.size() > 5 && b.compare(b.size() - 5, 5, "Front") == 0) {
                    b = b.substr(0, b.size() - 5) + "Rear";
                    std::cerr << name << ": rear brakes " << b << "\n";
                }
            d.s(k + "Left Brake Input File", brakes[0]);
            d.s(k + "Right Brake Input File", brakes[1]);
            for (size_t j = 0; j < w.size(); j++) {
                wheels << variant << ',' << i << ',' << j;
                push(wheels, v.GetSpindlePos((int)i, w[j]->GetSide()));
                push(wheels, w[j]->GetPos());
                auto brake = w[j]->GetSide() == LEFT ? a->m_brake_left : a->m_brake_right;
                if (auto* b = dynamic_cast<ChBrakeSimple*>(brake.get()))
                    wheels << ",0," << b->GetMaxBrakingTorque();
                else if (auto* b = dynamic_cast<ChBrakeShafts*>(brake.get()))
                    wheels << ",1," << b->GetMaxBrakingTorque();
                else
                    throw std::runtime_error("unexpected brake");
                wheels << '\n';
            }
        }
        for (size_t s = 0; s < steerings.size(); s++) {
            const std::string k = "Steering Subsystems[" + std::to_string(s) + "]|";
            const auto& x = steerings[s]->GetRelTransform();
            d.s(k + "Input File", cls(steerings[s]));
            d.v3(k + "Location", x.GetPos());
            const auto q = x.GetRot();
            d.v(k + "Orientation", {q.e0(), q.e1(), q.e2(), q.e3()});
        }
        d.n("Wheelbase", v.GetWheelbase());
        d.n("Minimum Turning Radius", v.GetMinTurningRadius());
        d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
        const auto driveline = v.GetDriveline();
        d.s("Driveline|Input File", cls(driveline));
        std::vector<double> driven;
        for (int i : driveline->GetDrivenAxleIndexes())
            driven.push_back(i);
        // UAZBUS_Vehicle.cpp:127 sets both driven indexes of its 4WD driveline to
        // 1, so both differentials drive the rear axle and the front wheels are
        // free. The description holds the documented default, one index per
        // axle in order, which the readers require (strictly increasing).
        if (!std::is_sorted(driven.begin(), driven.end(), std::less_equal<double>())) {
            std::cerr << name << ": driven axles corrected to 0..n-1\n";
            for (size_t i = 0; i < driven.size(); i++)
                driven[i] = (double)i;
        }
        d.v("Driveline|Suspension Indexes", driven);
        d.tsv(table);
        double mass = 0;
        for (const auto& b : v.GetSystem()->GetBodies())
            mass += b->GetMass();
        csv << variant << ',' << mass << ',' << v.GetWheelbase() << ',' << v.GetMinTurningRadius() << ','
            << v.GetMaxSteeringAngle() << ',' << axles.size();
        push(csv, steerings.at(0)->GetSteeringLink()->GetPos());
        const auto& compiled = driveline->GetDrivenAxleIndexes();
        for (size_t i = 0; i < 2; i++)
            csv << ',' << (i < compiled.size() ? compiled[i] : -1);
        csv << '\n';
        variant++;
    };
    const auto nsc = ChContactMethod::NSC;
    const auto none = CollisionType::NONE;
    {
        citybus::CityBus_Vehicle v(false, BrakeType::SIMPLE, nsc, none);
        record("citybus", "CityBus_Vehicle", v);
    }
    {
        hmmwv::HMMWV_VehicleFull v(false, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, false,
                                   false, nsc, none);
        record("hmmwv", "HMMWV_VehicleFull", v);
    }
    {
        hmmwv::HMMWV_VehicleFull v(false, DrivelineTypeWV::RWD, BrakeType::SHAFTS, SteeringTypeWV::RACK_PINION, false,
                                   false, nsc, none);
        record("hmmwv", "HMMWV_VehicleFull_RWD_Shafts_RackPinion", v);
    }
    {
        hmmwv::HMMWV_VehicleReduced v(false, DrivelineTypeWV::AWD, BrakeType::SIMPLE, SteeringTypeWV::RACK_PINION, nsc,
                                      none);
        record("hmmwv", "HMMWV_VehicleReduced", v);
    }
    {
        mrole::mrole_VehicleReduced v(false, DrivelineTypeWV::AWD, BrakeType::SIMPLE, nsc, none);
        record("mrole", "mrole_VehicleReduced", v);
    }
    {
        uaz::UAZBUS_Vehicle v(false, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, nsc, none);
        record("uaz", "UAZBUS_Vehicle", v);
    }
    {
        uaz::UAZBUS_Vehicle v(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, nsc, none);
        record("uaz", "UAZBUS_Vehicle_Shafts", v);
    }
    if (!table || !csv || !wheels)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=("$models"/citybus/CityBus_{Vehicle,Chassis,Wheel,BrakeSimple,BrakeShafts,RotaryArm,Driveline2WD}.cpp
    "$models"/citybus/CityBus_{ToeBarLeafspringAxle,LeafspringAxle}.cpp
    "$models"/hmmwv/HMMWV_{VehicleFull,VehicleReduced,Chassis,Wheel}.cpp "$models"/hmmwv/brake/*.cpp
    "$models"/hmmwv/driveline/*.cpp "$models"/hmmwv/steering/*.cpp
    "$models"/hmmwv/suspension/HMMWV_DoubleWishbone{,Reduced}.cpp
    "$models"/mrole/mrole_{VehicleReduced,Chassis,Wheel,BrakeSimple,BrakeShafts,DoubleWishboneReduced}.cpp
    "$models"/mrole/mrole_{PitmanArm,PitmanArmShafts,RackPinion}.cpp "$models"/mrole/driveline/*.cpp
    "$models"/uaz/UAZBUS_{Vehicle,Chassis,Wheel,BrakeSimple,BrakeShafts,RotaryArm,Driveline2WD,Driveline4WD}.cpp
    "$models"/uaz/UAZBUS_{ToeBarLeafspringAxle,LeafspringAxle}.cpp)
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
