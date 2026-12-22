#!/usr/bin/env bash
# Usage: bash models-drivelines.sh BUILD OUT
# Reads the driveline classes of the HMMWV, Sedan and CityBus models
# (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the templates
#    ShaftsDriveline2WD, ShaftsDriveline4WD and SimpleDriveline (see
#    models-doc.h for the columns). This is
#    rust/src/vehicle_models/drivelines.tsv.
#  - drivelines.csv: the values of each class, from its getters. Columns:
#    variant, kind, then 16 values, zero padded:
#      kind 0 ShaftsDriveline2WD: motor block direction xyz, axle direction
#        xyz, driveshaft and differential box inertias [kg.m2], conical gear
#        ratio, axle differential locking limit [N.m];
#      kind 1 ShaftsDriveline4WD: motor block direction xyz, axle direction
#        xyz, inertias [kg.m2] of the driveshaft, the front and rear
#        driveshafts and the central, front and rear differential boxes, the
#        front and rear conical gear ratios, the axle and central differential
#        locking limits [N.m];
#      kind 2 SimpleDriveline: front torque fraction, front and rear
#        differential maximum biases, front and rear conical gear ratios.
#    Variants: 0 HMMWV_Driveline2WD, 1 Sedan_Driveline2WD,
#    2 CityBus_Driveline2WD, 3 HMMWV_Driveline4WD, 4 HMMWV_SimpleDriveline.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-drivelines.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "models-doc.h"

#include "chrono_vehicle/wheeled_vehicle/driveline/ShaftsDriveline2WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ShaftsDriveline4WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/SimpleDriveline.h"
#include "chrono_models/vehicle/citybus/CityBus_Driveline2WD.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_SimpleDriveline.h"
#include "chrono_models/vehicle/sedan/Sedan_Driveline2WD.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

template <class D>
static void directions(Doc& d, const D& x) {
    d.v3("Shaft Direction|Motor Block", x.m_dir_motor_block);
    d.v3("Shaft Direction|Axle", x.m_dir_axle);
}

static Doc doc2(const std::string& vehicle, const std::string& name, ChShaftsDriveline2WD& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", "ShaftsDriveline2WD");
    directions(d, x);
    d.n("Shaft Inertia|Driveshaft", x.GetDriveshaftInertia());
    d.n("Shaft Inertia|Differential Box", x.GetDifferentialBoxInertia());
    d.n("Gear Ratio|Conical Gear", x.GetConicalGearRatio());
    d.n("Axle Differential Locking Limit", x.GetAxleDifferentialLockingLimit());
    return d;
}

static Doc doc4(const std::string& vehicle, const std::string& name, ChShaftsDriveline4WD& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", "ShaftsDriveline4WD");
    directions(d, x);
    d.n("Shaft Inertia|Driveshaft", x.GetDriveshaftInertia());
    d.n("Shaft Inertia|Front Driveshaft", x.GetToFrontDiffShaftInertia());
    d.n("Shaft Inertia|Rear Driveshaft", x.GetToRearDiffShaftInertia());
    d.n("Shaft Inertia|Central Differential Box", x.GetCentralDifferentialBoxInertia());
    d.n("Shaft Inertia|Front Differential Box", x.GetFrontDifferentialBoxInertia());
    d.n("Shaft Inertia|Rear Differential Box", x.GetRearDifferentialBoxInertia());
    d.n("Gear Ratio|Front Conical Gear", x.GetFrontConicalGearRatio());
    d.n("Gear Ratio|Rear Conical Gear", x.GetRearConicalGearRatio());
    d.n("Axle Differential Locking Limit", x.GetAxleDifferentialLockingLimit());
    d.n("Central Differential Locking Limit", x.GetCentralDifferentialLockingLimit());
    return d;
}

static Doc docs(const std::string& vehicle, const std::string& name, ChSimpleDriveline& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", "SimpleDriveline");
    d.n("Front Torque Fraction", x.GetFrontTorqueFraction());
    d.n("Front Differential Max Bias", x.GetFrontDifferentialMaxBias());
    d.n("Rear Differential Max Bias", x.GetRearDifferentialMaxBias());
    d.n("Front Conical Gear Ratio", x.GetFrontConicalGearRatio());
    d.n("Rear Conical Gear Ratio", x.GetRearConicalGearRatio());
    return d;
}

template <class D>
static std::vector<double> dirs(const D& x) {
    const ChVector3d m = x.m_dir_motor_block, a = x.m_dir_axle;
    return {m.x(), m.y(), m.z(), a.x(), a.y(), a.z()};
}

static std::vector<double> values2(ChShaftsDriveline2WD& x) {
    auto v = dirs(x);
    for (double y : {x.GetDriveshaftInertia(), x.GetDifferentialBoxInertia(), x.GetConicalGearRatio(),
                     x.GetAxleDifferentialLockingLimit()})
        v.push_back(y);
    return v;
}

static std::vector<double> values4(ChShaftsDriveline4WD& x) {
    auto v = dirs(x);
    for (double y : {x.GetDriveshaftInertia(), x.GetToFrontDiffShaftInertia(), x.GetToRearDiffShaftInertia(),
                     x.GetCentralDifferentialBoxInertia(), x.GetFrontDifferentialBoxInertia(),
                     x.GetRearDifferentialBoxInertia(), x.GetFrontConicalGearRatio(), x.GetRearConicalGearRatio(),
                     x.GetAxleDifferentialLockingLimit(), x.GetCentralDifferentialLockingLimit()})
        v.push_back(y);
    return v;
}

static std::vector<double> valuess(ChSimpleDriveline& x) {
    return {x.GetFrontTorqueFraction(), x.GetFrontDifferentialMaxBias(), x.GetRearDifferentialMaxBias(),
            x.GetFrontConicalGearRatio(), x.GetRearConicalGearRatio()};
}

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/drivelines.csv"), trip(dir + "/roundtrip.csv");
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    auto record = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(table);
        csv << variant << ',' << kind;
        for (size_t i = 0; i < 16; i++)
            csv << ',' << (i < cls.size() ? cls[i] : 0.0);
        csv << '\n';
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
    };
    auto two = [&](const std::string& v, const std::string& n, ChShaftsDriveline2WD& x) {
        Doc d = doc2(v, n, x);
        std::ofstream(file) << d.json();
        ShaftsDriveline2WD j(file);
        record(0, d, values2(x), values2(j));
    };
    hmmwv::HMMWV_Driveline2WD h2("driveline");
    sedan::Sedan_Driveline2WD s2("driveline");
    citybus::CityBus_Driveline2WD c2("driveline");
    two("hmmwv", "HMMWV_Driveline2WD", h2);
    two("sedan", "Sedan_Driveline2WD", s2);
    two("citybus", "CityBus_Driveline2WD", c2);
    hmmwv::HMMWV_Driveline4WD h4("driveline");
    {
        Doc d = doc4("hmmwv", "HMMWV_Driveline4WD", h4);
        std::ofstream(file) << d.json();
        ShaftsDriveline4WD j(file);
        record(1, d, values4(h4), values4(j));
    }
    hmmwv::HMMWV_SimpleDriveline hs("driveline");
    {
        Doc d = docs("hmmwv", "HMMWV_SimpleDriveline", hs);
        std::ofstream(file) << d.json();
        SimpleDriveline j(file);
        record(2, d, valuess(hs), valuess(j));
    }
    std::remove(file.c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in hmmwv/driveline/HMMWV_{Driveline2WD,Driveline4WD,SimpleDriveline} sedan/Sedan_Driveline2WD \
    citybus/CityBus_Driveline2WD; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
