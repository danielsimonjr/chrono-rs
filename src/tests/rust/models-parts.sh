#!/usr/bin/env bash
# Usage: bash models-parts.sh BUILD OUT
# Reads the chassis, wheel and simple brake classes of the HMMWV, Sedan and
# CityBus models (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the templates
#    RigidChassis, Wheel and BrakeSimple (see models-doc.h for the columns).
#    The chassis becomes one component at its center of mass. This is
#    rust/src/vehicle_models/parts.tsv.
#  - parts.csv: the values of each class, from its public getters. Columns:
#    variant, kind, then 23 values, zero padded:
#      kind 0 chassis: mass [kg], COM xyz [m], inertia about the COM (3x3 by
#        rows) [kg.m2], driver position xyz [m] and orientation wxyz, rear
#        connector xyz [m];
#      kind 1 wheel: mass [kg], inertia xyz [kg.m2], radius and width [m];
#      kind 2 brake: maximum torque [N.m].
#    Variants: 0..2 HMMWV, Sedan and CityBus chassis, 3..5 their wheels and
#    6..8 their brakes.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the class and the C++ JSON template built from
#    the exported keys.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-parts.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include "models-doc.h"

#include "chrono_vehicle/chassis/RigidChassis.h"
#include "chrono_vehicle/wheeled_vehicle/brake/BrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"
#include "chrono_models/vehicle/citybus/CityBus_BrakeSimple.h"
#include "chrono_models/vehicle/citybus/CityBus_Chassis.h"
#include "chrono_models/vehicle/citybus/CityBus_Wheel.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Chassis.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Wheel.h"
#include "chrono_models/vehicle/hmmwv/brake/HMMWV_BrakeSimple.h"
#include "chrono_models/vehicle/sedan/Sedan_BrakeSimple.h"
#include "chrono_models/vehicle/sedan/Sedan_Chassis.h"
#include "chrono_models/vehicle/sedan/Sedan_Wheel.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

static Doc chassis_doc(const std::string& vehicle, const std::string& name, ChChassis& c) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Chassis", "RigidChassis");
    const ChMatrix33<> j = c.GetBodyInertia();
    const ChCoordsys<> driver = c.GetLocalDriverCoordsys();
    d.v3("Components[]|Centroidal Frame|Location", c.GetBodyCOMFrame().GetPos());
    d.v("Components[]|Centroidal Frame|Orientation", {1, 0, 0, 0});
    d.n("Components[]|Mass", c.GetBodyMass());
    d.v("Components[]|Moments of Inertia", {j(0, 0), j(1, 1), j(2, 2)});
    d.v("Components[]|Products of Inertia", {j(0, 1), j(0, 2), j(1, 2)});
    d.b("Components[]|Void", false);
    d.v3("Driver Position|Location", driver.pos);
    d.v("Driver Position|Orientation", {driver.rot.e0(), driver.rot.e1(), driver.rot.e2(), driver.rot.e3()});
    d.v3("Rear Connector Location", c.GetLocalPosRearConnector());
    return d;
}

static Doc wheel_doc(const std::string& vehicle, const std::string& name, ChWheel& w) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Wheel", "Wheel");
    d.n("Mass", w.GetWheelMass());
    d.v3("Inertia", w.GetWheelInertia());
    d.n("Visualization|Radius", w.GetRadius());
    d.n("Visualization|Width", w.GetWidth());
    return d;
}

static Doc brake_doc(const std::string& vehicle, const std::string& name, ChBrakeSimple& b) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Brake", "BrakeSimple");
    d.n("Maximum Torque", b.GetMaxBrakingTorque());
    return d;
}

static std::vector<double> chassis_values(ChChassis& c) {
    const ChMatrix33<> j = c.GetBodyInertia();
    const ChVector3d com = c.GetBodyCOMFrame().GetPos(), rear = c.GetLocalPosRearConnector();
    const ChCoordsys<> driver = c.GetLocalDriverCoordsys();
    std::vector<double> v{c.GetBodyMass(), com.x(), com.y(), com.z()};
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < 3; k++)
            v.push_back(j(r, k));
    for (double x : {driver.pos.x(), driver.pos.y(), driver.pos.z(), driver.rot.e0(), driver.rot.e1(),
                     driver.rot.e2(), driver.rot.e3(), rear.x(), rear.y(), rear.z()})
        v.push_back(x);
    return v;
}

static std::vector<double> wheel_values(ChWheel& w) {
    const ChVector3d i = w.GetWheelInertia();
    return {w.GetWheelMass(), i.x(), i.y(), i.z(), w.GetRadius(), w.GetWidth()};
}

static std::vector<double> brake_values(ChBrakeSimple& b) {
    return {b.GetMaxBrakingTorque()};
}

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/parts.csv"), trip(dir + "/roundtrip.csv");
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    auto record = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(table);
        csv << variant << ',' << kind;
        for (size_t i = 0; i < 23; i++)
            csv << ',' << (i < cls.size() ? cls[i] : 0.0);
        csv << '\n';
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
    };
    auto chassis = [&](const std::string& v, const std::string& n, ChChassis& c) {
        Doc d = chassis_doc(v, n, c);
        std::ofstream(file) << d.json();
        RigidChassis j(file);
        record(0, d, chassis_values(c), chassis_values(j));
    };
    auto wheel = [&](const std::string& v, const std::string& n, ChWheel& w) {
        Doc d = wheel_doc(v, n, w);
        std::ofstream(file) << d.json();
        Wheel j(file);
        record(1, d, wheel_values(w), wheel_values(j));
    };
    auto brake = [&](const std::string& v, const std::string& n, ChBrakeSimple& b) {
        Doc d = brake_doc(v, n, b);
        std::ofstream(file) << d.json();
        BrakeSimple j(file);
        record(2, d, brake_values(b), brake_values(j));
    };
    hmmwv::HMMWV_Chassis hc("chassis");
    sedan::Sedan_Chassis sc("chassis");
    citybus::CityBus_Chassis cc("chassis");
    chassis("hmmwv", "HMMWV_Chassis", hc);
    chassis("sedan", "Sedan_Chassis", sc);
    chassis("citybus", "CityBus_Chassis", cc);
    hmmwv::HMMWV_Wheel hw("wheel");
    sedan::Sedan_Wheel sw("wheel");
    citybus::CityBus_Wheel cw("wheel");
    wheel("hmmwv", "HMMWV_Wheel", hw);
    wheel("sedan", "Sedan_Wheel", sw);
    wheel("citybus", "CityBus_Wheel", cw);
    hmmwv::HMMWV_BrakeSimple hb("brake");
    sedan::Sedan_BrakeSimple sb("brake");
    citybus::CityBus_BrakeSimple cb("brake");
    brake("hmmwv", "HMMWV_BrakeSimple", hb);
    brake("sedan", "Sedan_BrakeSimple", sb);
    brake("citybus", "CityBus_BrakeSimple", cb);
    std::remove(file.c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in hmmwv/HMMWV_{Chassis,Wheel} hmmwv/brake/HMMWV_BrakeSimple sedan/Sedan_{Chassis,Wheel,BrakeSimple} \
    citybus/CityBus_{Chassis,Wheel,BrakeSimple}; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
