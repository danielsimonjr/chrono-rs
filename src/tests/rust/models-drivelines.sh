#!/usr/bin/env bash
# Usage: bash models-drivelines.sh BUILD OUT
# Reads the driveline classes of the ARTcar, BMW E90, CityBus, FEDA, Gator,
# G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Duro, Kraz,
# MTV and Unimog U401 models (chrono_models/vehicle)
# and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the templates
#    ShaftsDriveline2WD, ShaftsDriveline4WD, SimpleDriveline and
#    SimpleDrivelineXWD (see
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
#        differential maximum biases, front and rear conical gear ratios;
#      kind 3 SimpleDrivelineXWD: differential maximum bias;
#      kind 5 ShaftsDriveline8WD: motor block direction xyz, axle direction
#        xyz, inertias [kg.m2] of the driveshaft, the group and axle
#        differential input shafts and the axle differential boxes, the axle
#        conical gear ratio, the axle, group and central differential locking
#        limits [N.m].
#    Variants count the rows from 0: the 2WD classes, the 4WD classes, then
#    the simple drivelines, each kind in alphabetical order of the folder,
#    then those of the Duro, Kraz, MTV and Unimog U401 models in the same order,
#    then one block of the MAN, mrole and UAZBUS classes, kinds 0 to 3 in
#    turn, then mrole_Driveline6WD (kind 4, the columns of kind 1) and
#    mrole_Driveline8WD. The C++ has no JSON template for the last two: their
#    keys are those of the port templates ShaftsDriveline6WD and 8WD, without
#    a round trip.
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
#include "chrono_vehicle/wheeled_vehicle/driveline/SimpleDrivelineXWD.h"
#include "chrono_models/vehicle/artcar/ARTcar_Driveline4WD.h"
#include "chrono_models/vehicle/bmw/BMW_E90_Driveline.h"
#include "chrono_models/vehicle/citybus/CityBus_Driveline2WD.h"
#include "chrono_models/vehicle/feda/FEDA_Driveline4WD.h"
#include "chrono_models/vehicle/gator/Gator_Driveline2WD.h"
#include "chrono_models/vehicle/gclass/G500_Driveline4WD.h"
#include "chrono_models/vehicle/generic/driveline/Generic_Driveline2WD.h"
#include "chrono_models/vehicle/generic/driveline/Generic_Driveline4WD.h"
#include "chrono_models/vehicle/generic/driveline/Generic_SimpleDriveline.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline2WD.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_Driveline4WD.h"
#include "chrono_models/vehicle/hmmwv/driveline/HMMWV_SimpleDriveline.h"
#include "chrono_models/vehicle/jeep/Cherokee_Driveline4WD.h"
#include "chrono_models/vehicle/sedan/Sedan_Driveline2WD.h"
#include "chrono_models/vehicle/duro/Duro_Driveline4WD.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Driveline.h"
#include "chrono_models/vehicle/mtv/FMTV_Driveline4WD.h"
#include "chrono_models/vehicle/mtv/FMTV_SimpleDriveline.h"
#include "chrono_models/vehicle/unimog/U401_Driveline2WD.h"
#include "chrono_models/vehicle/unimog/U401_Driveline4WD.h"
#include "chrono_models/vehicle/man/MAN_5t_Driveline4WD.h"
#include "chrono_models/vehicle/man/MAN_5t_SimpleDriveline.h"
#include "chrono_models/vehicle/man/MAN_5t_SimpleDrivelineXWD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline2WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline4WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline6WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline8WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_SimpleDriveline.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_SimpleDrivelineXWD.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Driveline2WD.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Driveline4WD.h"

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

// The 4WD and 6WD classes have the same getters.
template <class D>
static Doc doc4(const std::string& vehicle, const std::string& name, D& x, const char* type = "ShaftsDriveline4WD") {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", type);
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

template <class D>
static std::vector<double> values4(D& x) {
    auto v = dirs(x);
    for (double y : {x.GetDriveshaftInertia(), x.GetToFrontDiffShaftInertia(), x.GetToRearDiffShaftInertia(),
                     x.GetCentralDifferentialBoxInertia(), x.GetFrontDifferentialBoxInertia(),
                     x.GetRearDifferentialBoxInertia(), x.GetFrontConicalGearRatio(), x.GetRearConicalGearRatio(),
                     x.GetAxleDifferentialLockingLimit(), x.GetCentralDifferentialLockingLimit()})
        v.push_back(y);
    return v;
}

static Doc doc8(const std::string& vehicle, const std::string& name, ChShaftsDriveline8WD& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", "ShaftsDriveline8WD");
    directions(d, x);
    d.n("Shaft Inertia|Driveshaft", x.GetDriveshaftInertia());
    d.n("Shaft Inertia|Group Differential Input Shaft", x.GetGroupDiffInputShaftInertia());
    d.n("Shaft Inertia|Axle Differential Input Shaft", x.GetAxleDiffInputShaftInertia());
    d.n("Shaft Inertia|Axle Differential Box", x.GetAxleDiffBoxInertia());
    d.n("Gear Ratio|Axle Conical Gear", x.GetAxleDiffConicalGearRatio());
    d.n("Axle Differential Locking Limit", x.GetAxleDifferentialLockingLimit());
    d.n("Group Differential Locking Limit", x.GetGroupDifferentialLockingLimit());
    d.n("Central Differential Locking Limit", x.GetCentralDifferentialLockingLimit());
    return d;
}

static std::vector<double> values8(ChShaftsDriveline8WD& x) {
    auto v = dirs(x);
    for (double y : {x.GetDriveshaftInertia(), x.GetGroupDiffInputShaftInertia(), x.GetAxleDiffInputShaftInertia(),
                     x.GetAxleDiffBoxInertia(), x.GetAxleDiffConicalGearRatio(), x.GetAxleDifferentialLockingLimit(),
                     x.GetGroupDifferentialLockingLimit(), x.GetCentralDifferentialLockingLimit()})
        v.push_back(y);
    return v;
}

static Doc docx(const std::string& vehicle, const std::string& name, ChSimpleDrivelineXWD& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Driveline", "SimpleDrivelineXWD");
    d.n("Differential Max Bias", x.GetDifferentialMaxBias());
    return d;
}

static std::vector<double> valuesx(ChSimpleDrivelineXWD& x) {
    return {x.GetDifferentialMaxBias()};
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
    auto four = [&](const std::string& v, const std::string& n, ChShaftsDriveline4WD& x) {
        Doc d = doc4(v, n, x);
        std::ofstream(file) << d.json();
        ShaftsDriveline4WD j(file);
        record(1, d, values4(x), values4(j));
    };
    auto simple = [&](const std::string& v, const std::string& n, ChSimpleDriveline& x) {
        Doc d = docs(v, n, x);
        std::ofstream(file) << d.json();
        SimpleDriveline j(file);
        record(2, d, valuess(x), valuess(j));
    };
    {
        bmw::BMW_E90_Driveline b("driveline");
        citybus::CityBus_Driveline2WD c("driveline");
        gator::Gator_Driveline2WD g("driveline");
        generic::Generic_Driveline2WD n("driveline");
        hmmwv::HMMWV_Driveline2WD h("driveline");
        sedan::Sedan_Driveline2WD s("driveline");
        two("bmw", "BMW_E90_Driveline", b);
        two("citybus", "CityBus_Driveline2WD", c);
        two("gator", "Gator_Driveline2WD", g);
        two("generic", "Generic_Driveline2WD", n);
        two("hmmwv", "HMMWV_Driveline2WD", h);
        two("sedan", "Sedan_Driveline2WD", s);
    }
    {
        artcar::ARTcar_Driveline4WD a("driveline");
        feda::FEDA_Driveline4WD f("driveline");
        gclass::G500_Driveline4WD m("driveline");
        generic::Generic_Driveline4WD n("driveline");
        hmmwv::HMMWV_Driveline4WD h("driveline");
        jeep::Cherokee_Driveline4WD j("driveline");
        four("artcar", "ARTcar_Driveline4WD", a);
        four("feda", "FEDA_Driveline4WD", f);
        four("gclass", "G500_Driveline4WD", m);
        four("generic", "Generic_Driveline4WD", n);
        four("hmmwv", "HMMWV_Driveline4WD", h);
        four("jeep", "Cherokee_Driveline4WD", j);
    }
    {
        generic::Generic_SimpleDriveline n("driveline");
        hmmwv::HMMWV_SimpleDriveline h("driveline");
        simple("generic", "Generic_SimpleDriveline", n);
        simple("hmmwv", "HMMWV_SimpleDriveline", h);
    }
    // Duro, Kraz, MTV and Unimog U401, after the classes above: 2WD, 4WD, simple.
    {
        unimog::U401_Driveline2WD u2("driveline");
        duro::Duro_Driveline4WD d("driveline");
        kraz::Kraz_tractor_Driveline k("driveline");
        fmtv::FMTV_Driveline4WD f("driveline");
        unimog::U401_Driveline4WD u4("driveline");
        fmtv::FMTV_SimpleDriveline fs("driveline");
        two("unimog", "U401_Driveline2WD", u2);
        four("duro", "Duro_Driveline4WD", d);
        four("kraz", "Kraz_tractor_Driveline", k);
        four("mtv", "FMTV_Driveline4WD", f);
        four("unimog", "U401_Driveline4WD", u4);
        simple("mtv", "FMTV_SimpleDriveline", fs);
    }
    auto xwd = [&](const std::string& v, const std::string& n, ChSimpleDrivelineXWD& x) {
        Doc d = docx(v, n, x);
        std::ofstream(file) << d.json();
        SimpleDrivelineXWD j(file);
        record(3, d, valuesx(x), valuesx(j));
    };
    {
        // Block of the MAN, mrole and UAZBUS drivelines, kinds in the order above.
        mrole::mrole_Driveline2WD r2("driveline");
        uaz::UAZBUS_Driveline2WD u2("driveline");
        two("mrole", "mrole_Driveline2WD", r2);
        two("uaz", "UAZBUS_Driveline2WD", u2);
        man::MAN_5t_Driveline4WD m4("driveline");
        mrole::mrole_Driveline4WD r4("driveline");
        uaz::UAZBUS_Driveline4WD u4("driveline");
        four("man", "MAN_5t_Driveline4WD", m4);
        four("mrole", "mrole_Driveline4WD", r4);
        four("uaz", "UAZBUS_Driveline4WD", u4);
        man::MAN_5t_SimpleDriveline ms("driveline");
        mrole::mrole_SimpleDriveline rs("driveline");
        simple("man", "MAN_5t_SimpleDriveline", ms);
        simple("mrole", "mrole_SimpleDriveline", rs);
        man::MAN_5t_SimpleDrivelineXWD mx("driveline");
        mrole::mrole_SimpleDrivelineXWD rx("driveline");
        xwd("man", "MAN_5t_SimpleDrivelineXWD", mx);
        xwd("mrole", "mrole_SimpleDrivelineXWD", rx);
        // Never destroyed: ~ChShaftsDriveline6WD and 8WD read their central differential without checking that Initialize made it.
        auto& r6 = *new mrole::mrole_Driveline6WD("driveline");
        auto& r8 = *new mrole::mrole_Driveline8WD("driveline");
        record(4, doc4("mrole", "mrole_Driveline6WD", r6, "ShaftsDriveline6WD"), values4(r6), values4(r6));
        record(5, doc8("mrole", "mrole_Driveline8WD", r8), values8(r8), values8(r8));
    }
    std::remove(file.c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_Driveline4WD bmw/BMW_E90_Driveline citybus/CityBus_Driveline2WD feda/FEDA_Driveline4WD \
    gator/Gator_Driveline2WD gclass/G500_Driveline4WD generic/driveline/Generic_{Driveline2WD,Driveline4WD,SimpleDriveline} \
    hmmwv/driveline/HMMWV_{Driveline2WD,Driveline4WD,SimpleDriveline} jeep/Cherokee_Driveline4WD sedan/Sedan_Driveline2WD \
    duro/Duro_Driveline4WD kraz/Kraz_tractor_Driveline mtv/FMTV_{Driveline4WD,SimpleDriveline} unimog/U401_Driveline{2WD,4WD} \
    man/MAN_5t_{Driveline4WD,SimpleDriveline,SimpleDrivelineXWD} \
    mrole/driveline/mrole_{Driveline2WD,Driveline4WD,Driveline6WD,Driveline8WD,SimpleDriveline,SimpleDrivelineXWD} uaz/UAZBUS_Driveline{2WD,4WD}; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
