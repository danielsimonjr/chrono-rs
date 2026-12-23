#!/usr/bin/env bash
# Usage: bash models-steering.sh BUILD OUT
# Reads the steering classes of the ARTcar, BMW E90, CityBus, FEDA, Gator,
# G500, Generic, HMMWV, Jeep Cherokee and Sedan models, then of the Duro,
# Kraz, MTV and Unimog U401 models (chrono_models/vehicle)
# and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the templates
#    PitmanArm, RackPinion and RotaryArm (see models-doc.h for the columns).
#    HMMWV_PitmanArmShafts has no JSON template in Chrono: its arm and link
#    are described as a PitmanArm whose limit is the arm angle, the steering
#    wheel angle over the column gear ratio. This is
#    rust/src/vehicle_models/steering.tsv.
#  - steering.csv: the values of each class, from its getters. Columns:
#    variant, kind, then 60 values, zero padded:
#      kind 0 PitmanArm: steering link mass [kg], COM xyz [m], moments and
#        products of inertia [kg.m2], radius [m]; the same for the Pitman arm;
#        maximum angle [rad]; locations xyz [m] of the revolute joint,
#        universal joint, idler revolute and spherical joints, Pitman side and
#        idler side tierods; directions xyz of the revolute joint, the
#        universal joint arm and link axes and the idler revolute joint;
#      kind 1 RackPinion: link mass [kg], inertia xyz [kg.m2], COM offset,
#        radius and length [m], pinion radius [m], maximum angle [rad];
#      kind 2 RotaryArm: arm mass [kg], moments and products of inertia
#        [kg.m2], radius [m], maximum angle [rad], rotation point and
#        draglink point xyz [m], rotation axis xyz;
#      kind 3 PitmanArmShafts: the 53 PitmanArm values with the maximum angle
#        of the arm, then the column gear ratio, the column inertia [kg.m2]
#        and the column compliance [N.m/rad] (named compliance in Chrono, it is
#        the stiffness of the torsional spring of the column).
#    Variants count the rows from 0: the Pitman arms, rack-pinions, rotary
#    arms, then HMMWV_PitmanArmShafts, each kind in alphabetical order of the
#    folder, then the rotary arms of the Duro, Kraz, MTV and Unimog U401,
#    then one block of the MAN, mrole and UAZBUS classes, kinds 0 to 3
#    in turn. mrole_PitmanArmShafts is described as HMMWV_PitmanArmShafts.
#    The column of a PitmanArmShafts class is written in the port keys
#    "Steering Column|Gear Ratio", "Inertia" and "Compliance" [N.m/rad] of
#    rust/src/vehicle_models.rs (pitman_column); the C++ template ignores them.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the class and the C++ JSON template built from
#    the exported keys (the column values of HMMWV_PitmanArmShafts are left
#    out).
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-steering.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "models-doc.h"

#include "chrono_vehicle/wheeled_vehicle/steering/PitmanArm.h"
#include "chrono_vehicle/wheeled_vehicle/steering/RackPinion.h"
#include "chrono_vehicle/wheeled_vehicle/steering/RotaryArm.h"
#include "chrono_models/vehicle/bmw/BMW_E90_Steering.h"
#include "chrono_models/vehicle/citybus/CityBus_RackPinion.h"
#include "chrono_models/vehicle/citybus/CityBus_RotaryArm.h"
#include "chrono_models/vehicle/artcar/ARTcar_PitmanArm.h"
#include "chrono_models/vehicle/feda/FEDA_PitmanArm.h"
#include "chrono_models/vehicle/gator/Gator_RackPinion.h"
#include "chrono_models/vehicle/gclass/G500_RotaryArm.h"
#include "chrono_models/vehicle/generic/steering/Generic_PitmanArm.h"
#include "chrono_models/vehicle/generic/steering/Generic_RackPinion.h"
#include "chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArm.h"
#include "chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.h"
#include "chrono_models/vehicle/hmmwv/steering/HMMWV_RackPinion.h"
#include "chrono_models/vehicle/jeep/Cherokee_Steering.h"
#include "chrono_models/vehicle/sedan/Sedan_RackPinion.h"
#include "chrono_models/vehicle/duro/Duro_RotaryArm.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Steering.h"
#include "chrono_models/vehicle/mtv/FMTV_RotaryArm.h"
#include "chrono_models/vehicle/unimog/U401_RotaryArm.h"
#include "chrono_models/vehicle/man/MAN_10t_RotaryArm2.h"
#include "chrono_models/vehicle/man/MAN_5t_RotaryArm.h"
#include "chrono_models/vehicle/mrole/mrole_PitmanArm.h"
#include "chrono_models/vehicle/mrole/mrole_PitmanArmShafts.h"
#include "chrono_models/vehicle/mrole/mrole_RackPinion.h"
#include "chrono_models/vehicle/uaz/UAZBUS_RotaryArm.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// ChPitmanArm and ChPitmanArmShafts have the same getters and enumerations.
template <class P>
static Doc pitman_doc(const std::string& vehicle, const std::string& name, P& x, double max_angle) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Steering", "PitmanArm");
    d.b("Vehicle-Frame Inertia", x.m_vehicle_frame_inertia);
    d.n("Steering Link|Mass", x.getSteeringLinkMass());
    d.v3("Steering Link|COM", x.getLocation(P::STEERINGLINK));
    d.v3("Steering Link|Moments of Inertia", x.getSteeringLinkInertiaMoments());
    d.v3("Steering Link|Products of Inertia", x.getSteeringLinkInertiaProducts());
    d.n("Steering Link|Radius", x.getSteeringLinkRadius());
    d.n("Pitman Arm|Mass", x.getPitmanArmMass());
    d.v3("Pitman Arm|COM", x.getLocation(P::PITMANARM));
    d.v3("Pitman Arm|Moments of Inertia", x.getPitmanArmInertiaMoments());
    d.v3("Pitman Arm|Products of Inertia", x.getPitmanArmInertiaProducts());
    d.n("Pitman Arm|Radius", x.getPitmanArmRadius());
    d.v3("Revolute Joint|Location", x.getLocation(P::REV));
    d.v3("Revolute Joint|Direction", x.getDirection(P::REV_AXIS));
    d.n("Revolute Joint|Maximum Angle (deg)", max_angle * CH_RAD_TO_DEG);
    d.v3("Universal Joint|Location", x.getLocation(P::UNIV));
    d.v3("Universal Joint|Direction Arm", x.getDirection(P::UNIV_AXIS_ARM));
    d.v3("Universal Joint|Direction Link", x.getDirection(P::UNIV_AXIS_LINK));
    d.v3("Revolute-Spherical Joint|Location Chassis", x.getLocation(P::REVSPH_R));
    d.v3("Revolute-Spherical Joint|Location Link", x.getLocation(P::REVSPH_S));
    d.v3("Revolute-Spherical Joint|Direction", x.getDirection(P::REVSPH_AXIS));
    d.v3("Tierod Locations|Pitman Side", x.getLocation(P::TIEROD_PA));
    d.v3("Tierod Locations|Idler Side", x.getLocation(P::TIEROD_IA));
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

template <class P>
static std::vector<double> pitman_values(P& x, double max_angle) {
    std::vector<double> v{x.getSteeringLinkMass()};
    push(v, x.getLocation(P::STEERINGLINK));
    push(v, x.getSteeringLinkInertiaMoments());
    push(v, x.getSteeringLinkInertiaProducts());
    v.push_back(x.getSteeringLinkRadius());
    v.push_back(x.getPitmanArmMass());
    push(v, x.getLocation(P::PITMANARM));
    push(v, x.getPitmanArmInertiaMoments());
    push(v, x.getPitmanArmInertiaProducts());
    v.push_back(x.getPitmanArmRadius());
    v.push_back(max_angle);
    for (auto p : {P::REV, P::UNIV, P::REVSPH_R, P::REVSPH_S, P::TIEROD_PA, P::TIEROD_IA})
        push(v, x.getLocation(p));
    for (auto a : {P::REV_AXIS, P::UNIV_AXIS_ARM, P::UNIV_AXIS_LINK, P::REVSPH_AXIS})
        push(v, x.getDirection(a));
    return v;
}

static Doc rack_doc(const std::string& vehicle, const std::string& name, ChRackPinion& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Steering", "RackPinion");
    d.n("Steering Link|Mass", x.GetSteeringLinkMass());
    d.n("Steering Link|COM", x.GetSteeringLinkCOM());
    d.v3("Steering Link|Inertia", x.GetSteeringLinkInertia());
    d.n("Steering Link|Radius", x.GetSteeringLinkRadius());
    d.n("Steering Link|Length", x.GetSteeringLinkLength());
    d.n("Pinion|Radius", x.GetPinionRadius());
    d.n("Pinion|Maximum Angle (deg)", x.GetMaxAngle() * CH_RAD_TO_DEG);
    return d;
}

static std::vector<double> rack_values(ChRackPinion& x) {
    std::vector<double> v{x.GetSteeringLinkMass()};
    push(v, x.GetSteeringLinkInertia());
    for (double y : {x.GetSteeringLinkCOM(), x.GetSteeringLinkRadius(), x.GetSteeringLinkLength(),
                     x.GetPinionRadius(), x.GetMaxAngle()})
        v.push_back(y);
    return v;
}

static Doc rotary_doc(const std::string& vehicle, const std::string& name, ChRotaryArm& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Steering", "RotaryArm");
    d.b("Vehicle-Frame Inertia", x.m_vehicle_frame_inertia);
    d.n("Pitman Arm|Mass", x.getPitmanArmMass());
    d.n("Pitman Arm|Radius", x.getPitmanArmRadius());
    d.v3("Pitman Arm|Inertia", x.getPitmanArmInertiaMoments());
    d.v3("Pitman Arm|Inertia Products", x.getPitmanArmInertiaProducts());
    d.v3("Pitman Arm|Point of Rotation", x.getLocation(ChRotaryArm::ARM_C));
    d.v3("Pitman Arm|Point to Draglink", x.getLocation(ChRotaryArm::ARM_L));
    d.v3("Pitman Arm|Axis of Rotation", x.getDirection(ChRotaryArm::REV_AXIS));
    d.n("Pitman Arm|Maximum Angle (deg)", x.getMaxAngle() * CH_RAD_TO_DEG);
    return d;
}

static std::vector<double> rotary_values(ChRotaryArm& x) {
    std::vector<double> v{x.getPitmanArmMass()};
    push(v, x.getPitmanArmInertiaMoments());
    push(v, x.getPitmanArmInertiaProducts());
    v.push_back(x.getPitmanArmRadius());
    v.push_back(x.getMaxAngle());
    push(v, x.getLocation(ChRotaryArm::ARM_C));
    push(v, x.getLocation(ChRotaryArm::ARM_L));
    push(v, x.getDirection(ChRotaryArm::REV_AXIS));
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
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/steering.csv"), trip(dir + "/roundtrip.csv");
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    auto record = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(table);
        csv << variant << ',' << kind;
        for (size_t i = 0; i < 60; i++)
            csv << ',' << (i < cls.size() ? cls[i] : 0.0);
        csv << '\n';
        std::vector<double> head(cls.begin(), cls.begin() + std::min(cls.size(), json.size()));
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << difference(head, json) << '\n';
    };
    auto pitman = [&](const std::string& v, const std::string& n, ChPitmanArm& x) {
        Doc d = pitman_doc(v, n, x, x.getMaxAngle());
        std::ofstream(file) << d.json();
        PitmanArm j(file);
        record(0, d, pitman_values(x, x.getMaxAngle()), pitman_values(j, j.getMaxAngle()));
    };
    auto rack = [&](const std::string& v, const std::string& n, ChRackPinion& x) {
        Doc d = rack_doc(v, n, x);
        std::ofstream(file) << d.json();
        RackPinion j(file);
        record(1, d, rack_values(x), rack_values(j));
    };
    auto rotary = [&](const std::string& v, const std::string& n, ChRotaryArm& x) {
        Doc d = rotary_doc(v, n, x);
        std::ofstream(file) << d.json();
        RotaryArm j(file);
        record(2, d, rotary_values(x), rotary_values(j));
    };
    {
        artcar::ARTcar_PitmanArm a("steering");
        feda::FEDA_PitmanArm f("steering");
        generic::Generic_PitmanArm n("steering");
        hmmwv::HMMWV_PitmanArm h("steering");
        pitman("artcar", "ARTcar_PitmanArm", a);
        pitman("feda", "FEDA_PitmanArm", f);
        pitman("generic", "Generic_PitmanArm", n);
        pitman("hmmwv", "HMMWV_PitmanArm", h);
    }
    {
        bmw::BMW_E90_Steering b("steering");
        citybus::CityBus_RackPinion c("steering");
        gator::Gator_RackPinion g("steering");
        generic::Generic_RackPinion n("steering");
        hmmwv::HMMWV_RackPinion h("steering");
        sedan::Sedan_RackPinion s("steering");
        rack("bmw", "BMW_E90_Steering", b);
        rack("citybus", "CityBus_RackPinion", c);
        rack("gator", "Gator_RackPinion", g);
        rack("generic", "Generic_RackPinion", n);
        rack("hmmwv", "HMMWV_RackPinion", h);
        rack("sedan", "Sedan_RackPinion", s);
    }
    {
        citybus::CityBus_RotaryArm c("steering");
        gclass::G500_RotaryArm m("steering");
        jeep::Cherokee_Steering j("steering");
        rotary("citybus", "CityBus_RotaryArm", c);
        rotary("gclass", "G500_RotaryArm", m);
        rotary("jeep", "Cherokee_Steering", j);
    }
    auto shafts = [&](const std::string& v, const std::string& n, ChPitmanArmShafts& x) {
        const double arm = x.getMaxAngle() / x.getGearRatio();
        Doc d = pitman_doc(v, n, x, arm);
        // Port keys of the column, which the C++ PitmanArm template ignores.
        d.n("Steering Column|Gear Ratio", x.getGearRatio());
        d.n("Steering Column|Inertia", x.getSteeringColumnInertia());
        d.n("Steering Column|Compliance", x.getSteeringCompliance());
        std::ofstream(file) << d.json();
        PitmanArm j(file);
        auto values = pitman_values(x, arm);
        for (double y : {x.getGearRatio(), x.getSteeringColumnInertia(), x.getSteeringCompliance()})
            values.push_back(y);
        record(3, d, values, pitman_values(j, j.getMaxAngle()));
    };
    hmmwv::HMMWV_PitmanArmShafts hs("steering", false);
    shafts("hmmwv", "HMMWV_PitmanArmShafts", hs);
    // Duro, Kraz, MTV and Unimog U401, after the classes above.
    {
        duro::Duro_RotaryArm d("steering");
        kraz::Kraz_tractor_Steering k("steering");
        fmtv::FMTV_RotaryArm f("steering");
        unimog::U401_RotaryArm u("steering");
        rotary("duro", "Duro_RotaryArm", d);
        rotary("kraz", "Kraz_tractor_Steering", k);
        rotary("mtv", "FMTV_RotaryArm", f);
        rotary("unimog", "U401_RotaryArm", u);
    }
    {
        // Block of the MAN, mrole and UAZBUS steering classes, kinds in the order above.
        mrole::mrole_PitmanArm rp("steering");
        pitman("mrole", "mrole_PitmanArm", rp);
        mrole::mrole_RackPinion1 r1("steering");
        mrole::mrole_RackPinion2 r2("steering");
        rack("mrole", "mrole_RackPinion1", r1);
        rack("mrole", "mrole_RackPinion2", r2);
        man::MAN_5t_RotaryArm m5("steering");
        man::MAN_10t_RotaryArm2 m10("steering");
        uaz::UAZBUS_RotaryArm u("steering");
        rotary("man", "MAN_5t_RotaryArm", m5);
        rotary("man", "MAN_10t_RotaryArm2", m10);
        rotary("uaz", "UAZBUS_RotaryArm", u);
        mrole::mrole_PitmanArmShafts rs("steering", false);
        shafts("mrole", "mrole_PitmanArmShafts", rs);
    }
    std::remove(file.c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_PitmanArm bmw/BMW_E90_Steering citybus/CityBus_{RackPinion,RotaryArm} feda/FEDA_PitmanArm \
    gator/Gator_RackPinion gclass/G500_RotaryArm generic/steering/Generic_{PitmanArm,RackPinion} \
    hmmwv/steering/HMMWV_{PitmanArm,PitmanArmShafts,RackPinion} jeep/Cherokee_Steering sedan/Sedan_RackPinion \
    duro/Duro_RotaryArm kraz/Kraz_tractor_Steering mtv/FMTV_RotaryArm unimog/U401_RotaryArm \
    man/MAN_5t_RotaryArm man/MAN_10t_RotaryArm2 mrole/mrole_{PitmanArm,PitmanArmShafts,RackPinion} uaz/UAZBUS_RotaryArm; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
