#!/usr/bin/env bash
# Usage: bash models-subsystems.sh BUILD OUT
# Reads the anti-roll bar and balancer classes of chrono_models/vehicle
# (FMTV_AntirollBarRSD, MTV_Balancer, Generic_AntirollBarRSD, FEDA_AntirollBarRSD)
# and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the AntirollBarRSD and
#    Balancer templates (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/subsystems.tsv. MTV_Balancer has no bushing data
#    and is written with its pitch limit, as a kinematic revolute joint.
#  - subsystems.csv: the values of each class, from its getters. Columns:
#    variant, kind, then 17 values, zero padded:
#      kind 0 AntirollBarRSD: arm mass [kg], arm inertia xyz [kg.m2], arm
#        length, width and radius [m], droplink height [m], spring
#        coefficient [N.m/rad], damping coefficient [N.m.s/rad];
#      kind 1 Balancer: beam mass [kg], COM xyz [m], inertia xyz [kg.m2],
#        size xyz [m], pin location xyz [m], pin direction xyz, maximum
#        pitch [rad].
#    Variant 0 is FMTV_AntirollBarRSD, variant 1 MTV_Balancer, variant 2
#    Generic_AntirollBarRSD (description in generic-subsystems.tsv), variant 3
#    FEDA_AntirollBarRSD (description in feda-subsystems.tsv); both files are
#    in rust/src/vehicle_models.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the class and the C++ JSON template built from
#    the exported keys.
# The program reads private members of the compiled objects, so it is built
# with -fno-access-control. The build needs Chrono_vehicle; the model sources
# are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-subsystems.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "models-doc.h"

#include "chrono_vehicle/wheeled_vehicle/antirollbar/AntirollBarRSD.h"
#include "chrono_models/vehicle/generic/Generic_AntirollBarRSD.h"
#include "chrono_models/vehicle/feda/FEDA_AntirollBarRSD.h"
#include "chrono_vehicle/wheeled_vehicle/subchassis/Balancer.h"
#include "chrono_models/vehicle/mtv/FMTV_AntiRollBar.h"
#include "chrono_models/vehicle/mtv/MTV_Balancer.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

static Doc antiroll_doc(const std::string& vehicle, const std::string& name, ChAntirollBarRSD& a) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Antirollbar", "AntirollBarRSD");
    d.n("Arm|Mass", a.getArmMass());
    d.v3("Arm|Inertia", a.getArmInertia());
    d.n("Arm|Length", a.getArmLength());
    d.n("Arm|Width", a.getArmWidth());
    d.n("Arm|Radius", a.getArmRadius());
    d.n("Droplink|Height", a.getDroplinkHeight());
    d.n("RSD|Spring Coefficient", a.getSpringCoefficient());
    d.n("RSD|Damping Coefficient", a.getDampingCoefficient());
    return d;
}

static Doc balancer_doc(const std::string& vehicle, const std::string& name, ChBalancer& b) {
    if (b.GetBushingData())
        throw std::runtime_error("a balancer with bushing data has no pitch limit");
    Doc d;
    modeldoc::header(d, vehicle, name, "Subchassis", "Balancer");
    d.n("Beam|Mass", b.GetBalancerBeamMass());
    d.v3("Beam|COM", b.GetLocation(ChBalancer::BEAM));
    d.v3("Beam|Inertia", b.GetBalancerBeamInertia());
    d.v3("Beam|Size", b.GetBalancerBeamDimensions());
    d.v3("Beam|Pin Location", b.GetLocation(ChBalancer::REVOLUTE));
    d.v3("Beam|Pin Direction", b.GetDirection());
    d.n("Maximum Pitch", b.GetBalancerMaxPitch());
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.insert(v.end(), {x.x(), x.y(), x.z()});
}

static std::vector<double> antiroll_values(ChAntirollBarRSD& a) {
    std::vector<double> v{a.getArmMass()};
    push(v, a.getArmInertia());
    for (double x : {a.getArmLength(), a.getArmWidth(), a.getArmRadius(), a.getDroplinkHeight(),
                     a.getSpringCoefficient(), a.getDampingCoefficient()})
        v.push_back(x);
    return v;
}

static std::vector<double> balancer_values(ChBalancer& b) {
    std::vector<double> v{b.GetBalancerBeamMass()};
    push(v, b.GetLocation(ChBalancer::BEAM));
    push(v, b.GetBalancerBeamInertia());
    push(v, b.GetBalancerBeamDimensions());
    push(v, b.GetLocation(ChBalancer::REVOLUTE));
    push(v, b.GetDirection());
    v.push_back(b.GetBalancerMaxPitch());
    return v;
}

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/subsystems.csv"), trip(dir + "/roundtrip.csv");
    std::ofstream generic(dir + "/generic-subsystems.tsv"), feda(dir + "/feda-subsystems.tsv");
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    const std::string file = dir + "/part.json";
    int variant = 0;
    auto record = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(d.vehicle == "generic" ? generic : d.vehicle == "feda" ? feda : table);
        csv << variant << ',' << kind;
        for (size_t i = 0; i < 17; i++)
            csv << ',' << (i < cls.size() ? cls[i] : 0.0);
        csv << '\n';
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
    };
    {
        fmtv::FMTV_AntirollBarRSD a("antiroll");
        Doc d = antiroll_doc("mtv", "FMTV_AntirollBarRSD", a);
        std::ofstream(file) << d.json();
        AntirollBarRSD j(file);
        record(0, d, antiroll_values(a), antiroll_values(j));
    }
    {
        fmtv::MTV_Balancer b("balancer");
        Doc d = balancer_doc("mtv", "MTV_Balancer", b);
        std::ofstream(file) << d.json();
        Balancer j(file);
        record(1, d, balancer_values(b), balancer_values(j));
    }
    auto antiroll = [&](const std::string& vehicle, const std::string& name, ChAntirollBarRSD& a) {
        Doc d = antiroll_doc(vehicle, name, a);
        std::ofstream(file) << d.json();
        AntirollBarRSD j(file);
        record(0, d, antiroll_values(a), antiroll_values(j));
    };
    generic::Generic_AntirollBarRSD ga("antiroll");
    antiroll("generic", "Generic_AntirollBarRSD", ga);
    feda::FEDA_AntirollBarRSD fa("antiroll");
    antiroll("feda", "FEDA_AntirollBarRSD", fa);
    std::remove(file.c_str());
    if (!table || !csv || !trip || !generic || !feda)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/mtv/FMTV_AntiRollBar.cpp" "$models/mtv/MTV_Balancer.cpp" \
    "$models/generic/Generic_AntirollBarRSD.cpp" "$models/feda/FEDA_AntirollBarRSD.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
