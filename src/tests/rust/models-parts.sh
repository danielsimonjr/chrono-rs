#!/usr/bin/env bash
# Usage: bash models-parts.sh BUILD OUT
# Reads the chassis, wheel, simple brake and shaft brake classes of the ARTcar,
# BMW E90, CityBus, FEDA, Gator, G500, Generic, HMMWV, Jeep Cherokee and Sedan
# models, and those of the Duro, Kraz, MTV and Unimog U401 models with their
# rear chassis and chassis connectors, then those of the MAN (5t, 7t, 10t),
# mrole and UAZBUS models with the CityBus and HMMWV shaft brakes
# (chrono_models/vehicle), and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the templates
#    RigidChassis, RigidChassisRear, ChassisConnectorTorsion,
#    ChassisConnectorFifthWheel, Wheel, BrakeSimple and BrakeShafts (see models-doc.h for the
#    columns). Each kind lists its models in alphabetical order of the folder.
#    The chassis becomes one component at its center of mass. This is
#    rust/src/vehicle_models/parts.tsv.
#  - parts.csv: the values of each class, from its public getters. Columns:
#    variant, kind, then 23 values, zero padded:
#      kind 0 chassis: mass [kg], COM xyz [m], inertia about the COM (3x3 by
#        rows) [kg.m2], driver position xyz [m] and orientation wxyz, rear
#        connector xyz [m];
#      kind 1 wheel: mass [kg], inertia xyz [kg.m2], radius and width [m];
#      kind 2 simple brake: maximum torque [N.m];
#      kind 3 shaft brake: maximum torque [N.m], shaft inertia [kg.m2];
#      kind 4 rear chassis (RigidChassisRear): mass, COM, inertia about the
#        COM by rows, front and rear connector xyz [m];
#      kind 5 torsion chassis connector: torsional stiffness [N.m/rad];
#      kind 6 fifth wheel chassis connector: no value.
#    Variants count the rows from 0: chassis, wheels, simple brakes, shaft
#    brakes, then the classes of the Duro, Kraz, MTV (FMTV and LMTV) and
#    Unimog U401 models in one block: chassis, rear chassis, connectors,
#    wheels, simple brakes, shaft brakes; then the MAN, mrole, UAZBUS, CityBus
#    and HMMWV classes in one block: chassis, wheels, simple brakes, shaft
#    brakes. ARTcar_Wheel is ARTcar_WheelLeft,
#    whose parameters are those of ARTcar_WheelRight.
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
#include "chrono_vehicle/wheeled_vehicle/brake/BrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/BrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"
#include "chrono_models/vehicle/artcar/ARTcar_BrakeShafts.h"
#include "chrono_models/vehicle/artcar/ARTcar_BrakeSimple.h"
#include "chrono_models/vehicle/artcar/ARTcar_Chassis.h"
#include "chrono_models/vehicle/artcar/ARTcar_Wheel.h"
#include "chrono_models/vehicle/bmw/BMW_E90_BrakeShafts.h"
#include "chrono_models/vehicle/bmw/BMW_E90_Chassis.h"
#include "chrono_models/vehicle/bmw/BMW_E90_FrontWheel.h"
#include "chrono_models/vehicle/bmw/BMW_E90_RearWheel.h"
#include "chrono_models/vehicle/citybus/CityBus_BrakeSimple.h"
#include "chrono_models/vehicle/citybus/CityBus_Chassis.h"
#include "chrono_models/vehicle/citybus/CityBus_Wheel.h"
#include "chrono_models/vehicle/feda/FEDA_BrakeShafts.h"
#include "chrono_models/vehicle/feda/FEDA_BrakeSimple.h"
#include "chrono_models/vehicle/feda/FEDA_Chassis.h"
#include "chrono_models/vehicle/feda/FEDA_Wheel.h"
#include "chrono_models/vehicle/gator/Gator_BrakeShafts.h"
#include "chrono_models/vehicle/gator/Gator_BrakeSimple.h"
#include "chrono_models/vehicle/gator/Gator_Chassis.h"
#include "chrono_models/vehicle/gator/Gator_Wheel.h"
#include "chrono_models/vehicle/gclass/G500_BrakeShafts.h"
#include "chrono_models/vehicle/gclass/G500_BrakeSimple.h"
#include "chrono_models/vehicle/gclass/G500_Chassis.h"
#include "chrono_models/vehicle/gclass/G500_Wheel.h"
#include "chrono_models/vehicle/generic/Generic_Chassis.h"
#include "chrono_models/vehicle/generic/Generic_Wheel.h"
#include "chrono_models/vehicle/generic/brake/Generic_BrakeShafts.h"
#include "chrono_models/vehicle/generic/brake/Generic_BrakeSimple.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Chassis.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Wheel.h"
#include "chrono_models/vehicle/hmmwv/brake/HMMWV_BrakeSimple.h"
#include "chrono_models/vehicle/jeep/Cherokee_BrakeShafts.h"
#include "chrono_models/vehicle/jeep/Cherokee_Chassis.h"
#include "chrono_models/vehicle/jeep/Cherokee_Wheel.h"
#include "chrono_models/vehicle/sedan/Sedan_BrakeSimple.h"
#include "chrono_models/vehicle/sedan/Sedan_Chassis.h"
#include "chrono_models/vehicle/sedan/Sedan_Wheel.h"
#include "chrono_vehicle/chassis/ChassisConnectorFifthWheel.h"
#include "chrono_vehicle/chassis/ChassisConnectorTorsion.h"
#include "chrono_models/vehicle/duro/Duro_BrakeShafts.h"
#include "chrono_models/vehicle/duro/Duro_Chassis.h"
#include "chrono_models/vehicle/duro/Duro_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Brake.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Brake.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Wheel.h"
#include "chrono_models/vehicle/mtv/FMTV_BrakeShafts.h"
#include "chrono_models/vehicle/mtv/FMTV_BrakeSimple.h"
#include "chrono_models/vehicle/mtv/FMTV_ChassisFront.h"
#include "chrono_models/vehicle/mtv/FMTV_Wheel.h"
#include "chrono_models/vehicle/mtv/LMTV_ChassisRear.h"
#include "chrono_models/vehicle/mtv/MTV_ChassisRear.h"
#include "chrono_models/vehicle/unimog/U401_BrakeShafts.h"
#include "chrono_models/vehicle/unimog/U401_BrakeSimple.h"
#include "chrono_models/vehicle/unimog/U401_Chassis.h"
#include "chrono_models/vehicle/unimog/U401_Wheel.h"
#include "chrono_models/vehicle/citybus/CityBus_BrakeShafts.h"
#include "chrono_models/vehicle/hmmwv/brake/HMMWV_BrakeShafts.h"
#include "chrono_models/vehicle/man/MAN_10t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t_BrakeShafts.h"
#include "chrono_models/vehicle/man/MAN_5t_BrakeSimple.h"
#include "chrono_models/vehicle/man/MAN_5t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t_Wheel.h"
#include "chrono_models/vehicle/man/MAN_7t_Chassis.h"
#include "chrono_models/vehicle/mrole/mrole_BrakeShafts.h"
#include "chrono_models/vehicle/mrole/mrole_BrakeSimple.h"
#include "chrono_models/vehicle/mrole/mrole_Chassis.h"
#include "chrono_models/vehicle/mrole/mrole_Wheel.h"
#include "chrono_models/vehicle/uaz/UAZBUS_BrakeShafts.h"
#include "chrono_models/vehicle/uaz/UAZBUS_BrakeSimple.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Chassis.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Wheel.h"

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

static Doc rear_doc(const std::string& vehicle, const std::string& name, ChChassisRear& c) {
    Doc d;
    modeldoc::header(d, vehicle, name, "ChassisRear", "RigidChassisRear");
    const ChMatrix33<> j = c.GetBodyInertia();
    d.v3("Components[]|Centroidal Frame|Location", c.GetBodyCOMFrame().GetPos());
    d.v("Components[]|Centroidal Frame|Orientation", {1, 0, 0, 0});
    d.n("Components[]|Mass", c.GetBodyMass());
    d.v("Components[]|Moments of Inertia", {j(0, 0), j(1, 1), j(2, 2)});
    d.v("Components[]|Products of Inertia", {j(0, 1), j(0, 2), j(1, 2)});
    d.b("Components[]|Void", false);
    d.v3("Front Connector Location", c.GetLocalPosFrontConnector());
    d.v3("Rear Connector Location", c.GetLocalPosRearConnector());
    return d;
}

static Doc torsion_doc(const std::string& vehicle, const std::string& name, ChChassisConnectorTorsion& c) {
    Doc d;
    modeldoc::header(d, vehicle, name, "ChassisConnector", "ChassisConnectorTorsion");
    d.n("Torsional Stiffness", c.GetTorsionStiffness());
    return d;
}

static Doc fifth_wheel_doc(const std::string& vehicle, const std::string& name) {
    Doc d;
    modeldoc::header(d, vehicle, name, "ChassisConnector", "ChassisConnectorFifthWheel");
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

static Doc shafts_doc(const std::string& vehicle, const std::string& name, ChBrakeShafts& b) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Brake", "BrakeShafts");
    d.n("Maximum Torque", b.GetMaxBrakingTorque());
    d.n("Shaft Inertia", b.GetShaftInertia());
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

static std::vector<double> rear_values(ChChassisRear& c) {
    const ChMatrix33<> j = c.GetBodyInertia();
    const ChVector3d com = c.GetBodyCOMFrame().GetPos(), front = c.GetLocalPosFrontConnector(),
                     rear = c.GetLocalPosRearConnector();
    std::vector<double> v{c.GetBodyMass(), com.x(), com.y(), com.z()};
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < 3; k++)
            v.push_back(j(r, k));
    for (double x : {front.x(), front.y(), front.z(), rear.x(), rear.y(), rear.z()})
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

static std::vector<double> shafts_values(ChBrakeShafts& b) {
    return {b.GetMaxBrakingTorque(), b.GetShaftInertia()};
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
    auto shafts = [&](const std::string& v, const std::string& n, ChBrakeShafts& b) {
        Doc d = shafts_doc(v, n, b);
        std::ofstream(file) << d.json();
        BrakeShafts j(file);
        record(3, d, shafts_values(b), shafts_values(j));
    };
    {
        artcar::ARTcar_Chassis a("chassis");
        bmw::BMW_E90_Chassis b("chassis");
        citybus::CityBus_Chassis c("chassis");
        feda::FEDA_Chassis f("chassis");
        gator::Gator_Chassis g("chassis");
        gclass::G500_Chassis m("chassis");
        generic::Generic_Chassis n("chassis");
        hmmwv::HMMWV_Chassis h("chassis");
        jeep::Cherokee_Chassis j("chassis");
        sedan::Sedan_Chassis s("chassis");
        chassis("artcar", "ARTcar_Chassis", a);
        chassis("bmw", "BMW_E90_Chassis", b);
        chassis("citybus", "CityBus_Chassis", c);
        chassis("feda", "FEDA_Chassis", f);
        chassis("gator", "Gator_Chassis", g);
        chassis("gclass", "G500_Chassis", m);
        chassis("generic", "Generic_Chassis", n);
        chassis("hmmwv", "HMMWV_Chassis", h);
        chassis("jeep", "Cherokee_Chassis", j);
        chassis("sedan", "Sedan_Chassis", s);
    }
    {
        artcar::ARTcar_WheelLeft a("wheel");
        bmw::BMW_E90_FrontWheel bf("wheel");
        bmw::BMW_E90_RearWheel br("wheel");
        citybus::CityBus_Wheel c("wheel");
        feda::FEDA_Wheel f("wheel");
        gator::Gator_Wheel g("wheel");
        gclass::G500_Wheel m("wheel");
        generic::Generic_Wheel n("wheel");
        hmmwv::HMMWV_Wheel h("wheel");
        jeep::Cherokee_Wheel j("wheel");
        sedan::Sedan_Wheel s("wheel");
        wheel("artcar", "ARTcar_Wheel", a);
        wheel("bmw", "BMW_E90_FrontWheel", bf);
        wheel("bmw", "BMW_E90_RearWheel", br);
        wheel("citybus", "CityBus_Wheel", c);
        wheel("feda", "FEDA_Wheel", f);
        wheel("gator", "Gator_Wheel", g);
        wheel("gclass", "G500_Wheel", m);
        wheel("generic", "Generic_Wheel", n);
        wheel("hmmwv", "HMMWV_Wheel", h);
        wheel("jeep", "Cherokee_Wheel", j);
        wheel("sedan", "Sedan_Wheel", s);
    }
    {
        artcar::ARTcar_BrakeSimple a("brake");
        citybus::CityBus_BrakeSimple c("brake");
        feda::FEDA_BrakeSimple f("brake");
        gator::Gator_BrakeSimple g("brake");
        gclass::G500_BrakeSimpleFront mf("brake");
        gclass::G500_BrakeSimpleRear mr("brake");
        generic::Generic_BrakeSimple n("brake");
        hmmwv::HMMWV_BrakeSimple h("brake");
        sedan::Sedan_BrakeSimple s("brake");
        brake("artcar", "ARTcar_BrakeSimple", a);
        brake("citybus", "CityBus_BrakeSimple", c);
        brake("feda", "FEDA_BrakeSimple", f);
        brake("gator", "Gator_BrakeSimple", g);
        brake("gclass", "G500_BrakeSimpleFront", mf);
        brake("gclass", "G500_BrakeSimpleRear", mr);
        brake("generic", "Generic_BrakeSimple", n);
        brake("hmmwv", "HMMWV_BrakeSimple", h);
        brake("sedan", "Sedan_BrakeSimple", s);
    }
    {
        artcar::ARTcar_BrakeShafts a("brake");
        bmw::BMW_E90_BrakeShafts b("brake");
        feda::FEDA_BrakeShafts f("brake");
        gator::Gator_BrakeShafts g("brake");
        gclass::G500_BrakeShaftsFront mf("brake");
        gclass::G500_BrakeShaftsRear mr("brake");
        generic::Generic_BrakeShafts n("brake");
        jeep::Cherokee_BrakeShafts j("brake");
        shafts("artcar", "ARTcar_BrakeShafts", a);
        shafts("bmw", "BMW_E90_BrakeShafts", b);
        shafts("feda", "FEDA_BrakeShafts", f);
        shafts("gator", "Gator_BrakeShafts", g);
        shafts("gclass", "G500_BrakeShaftsFront", mf);
        shafts("gclass", "G500_BrakeShaftsRear", mr);
        shafts("generic", "Generic_BrakeShafts", n);
        shafts("jeep", "Cherokee_BrakeShafts", j);
    }
    // Duro, Kraz, MTV with FMTV and LMTV, and Unimog U401, after the classes above.
    {
        duro::Duro_Chassis d("chassis");
        kraz::Kraz_tractor_Chassis k("chassis");
        fmtv::FMTV_ChassisFront f("chassis");
        unimog::U401_Chassis u("chassis");
        chassis("duro", "Duro_Chassis", d);
        chassis("kraz", "Kraz_tractor_Chassis", k);
        chassis("mtv", "FMTV_ChassisFront", f);
        chassis("unimog", "U401_Chassis", u);
    }
    auto rear = [&](const std::string& v, const std::string& n, ChChassisRear& c) {
        Doc d = rear_doc(v, n, c);
        std::ofstream(file) << d.json();
        RigidChassisRear j(file);
        record(4, d, rear_values(c), rear_values(j));
    };
    {
        kraz::Kraz_trailer_Chassis k("chassis");
        fmtv::LMTV_ChassisRear l("chassis");
        fmtv::MTV_ChassisRear m("chassis");
        rear("kraz", "Kraz_trailer_Chassis", k);
        rear("mtv", "LMTV_ChassisRear", l);
        rear("mtv", "MTV_ChassisRear", m);
    }
    // Kind 5: torsion connector, its stiffness [N.m/rad]; kind 6: fifth wheel, no value.
    auto torsion = [&](const std::string& v, const std::string& n, ChChassisConnectorTorsion& c) {
        Doc d = torsion_doc(v, n, c);
        std::ofstream(file) << d.json();
        ChassisConnectorTorsion j(file);
        record(5, d, {c.GetTorsionStiffness()}, {j.GetTorsionStiffness()});
    };
    {
        fmtv::LMTV_ChassisConnector l("connector");
        fmtv::MTV_ChassisConnector m("connector");
        torsion("mtv", "LMTV_ChassisConnector", l);
        torsion("mtv", "MTV_ChassisConnector", m);
        kraz::Kraz_trailer_Connector k("connector");
        Doc d = fifth_wheel_doc("kraz", "Kraz_trailer_Connector");
        std::ofstream(file) << d.json();
        ChassisConnectorFifthWheel j(file);
        record(6, d, {}, {});
    }
    {
        duro::Duro_Wheel d("wheel");
        kraz::Kraz_tractor_Wheel k("wheel");
        kraz::Kraz_trailer_Wheel t("wheel");
        fmtv::FMTV_Wheel f("wheel");
        unimog::U401_Wheel u("wheel");
        wheel("duro", "Duro_Wheel", d);
        wheel("kraz", "Kraz_tractor_Wheel", k);
        wheel("kraz", "Kraz_trailer_Wheel", t);
        wheel("mtv", "FMTV_Wheel", f);
        wheel("unimog", "U401_Wheel", u);
    }
    {
        kraz::Kraz_tractor_Brake k("brake");
        kraz::Kraz_trailer_Brake t("brake");
        fmtv::FMTV_BrakeSimple f("brake");
        unimog::U401_BrakeSimple u("brake");
        brake("kraz", "Kraz_tractor_Brake", k);
        brake("kraz", "Kraz_trailer_Brake", t);
        brake("mtv", "FMTV_BrakeSimple", f);
        brake("unimog", "U401_BrakeSimple", u);
    }
    {
        duro::Duro_BrakeShafts d("brake");
        fmtv::FMTV_BrakeShafts f("brake");
        unimog::U401_BrakeShafts u("brake");
        shafts("duro", "Duro_BrakeShafts", d);
        shafts("mtv", "FMTV_BrakeShafts", f);
        shafts("unimog", "U401_BrakeShafts", u);
    }
    {
        // Block of the mrole, MAN, UAZBUS, CityBus and HMMWV parts.
        man::MAN_5t_Chassis m5("chassis");
        man::MAN_7t_Chassis m7("chassis");
        man::MAN_10t_Chassis m10("chassis");
        mrole::mrole_Chassis r("chassis");
        uaz::UAZBUS_Chassis u("chassis");
        chassis("man", "MAN_5t_Chassis", m5);
        chassis("man", "MAN_7t_Chassis", m7);
        chassis("man", "MAN_10t_Chassis", m10);
        chassis("mrole", "mrole_Chassis", r);
        chassis("uaz", "UAZBUS_Chassis", u);
        man::MAN_5t_Wheel mw("wheel");
        mrole::mrole_Wheel rw("wheel");
        uaz::UAZBUS_Wheel uw("wheel");
        wheel("man", "MAN_5t_Wheel", mw);
        wheel("mrole", "mrole_Wheel", rw);
        wheel("uaz", "UAZBUS_Wheel", uw);
        man::MAN_5t_BrakeSimple mb("brake");
        mrole::mrole_BrakeSimple rb("brake");
        uaz::UAZBUS_BrakeSimpleFront ubf("brake");
        uaz::UAZBUS_BrakeSimpleRear ubr("brake");
        brake("man", "MAN_5t_BrakeSimple", mb);
        brake("mrole", "mrole_BrakeSimple", rb);
        brake("uaz", "UAZBUS_BrakeSimpleFront", ubf);
        brake("uaz", "UAZBUS_BrakeSimpleRear", ubr);
        citybus::CityBus_BrakeShafts cs("brake");
        hmmwv::HMMWV_BrakeShafts hs("brake");
        man::MAN_5t_BrakeShafts ms("brake");
        mrole::mrole_BrakeShafts rs("brake");
        uaz::UAZBUS_BrakeShaftsFront usf("brake");
        uaz::UAZBUS_BrakeShaftsRear usr("brake");
        shafts("citybus", "CityBus_BrakeShafts", cs);
        shafts("hmmwv", "HMMWV_BrakeShafts", hs);
        shafts("man", "MAN_5t_BrakeShafts", ms);
        shafts("mrole", "mrole_BrakeShafts", rs);
        shafts("uaz", "UAZBUS_BrakeShaftsFront", usf);
        shafts("uaz", "UAZBUS_BrakeShaftsRear", usr);
    }
    std::remove(file.c_str());
    if (!table || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in artcar/ARTcar_{Chassis,Wheel,BrakeSimple,BrakeShafts} bmw/BMW_E90_{Chassis,FrontWheel,RearWheel,BrakeShafts} \
    citybus/CityBus_{Chassis,Wheel,BrakeSimple} feda/FEDA_{Chassis,Wheel,BrakeSimple,BrakeShafts} \
    gator/Gator_{Chassis,Wheel,BrakeSimple,BrakeShafts} gclass/G500_{Chassis,Wheel,BrakeSimple,BrakeShafts} \
    generic/Generic_{Chassis,Wheel} generic/brake/Generic_{BrakeSimple,BrakeShafts} hmmwv/HMMWV_{Chassis,Wheel} \
    hmmwv/brake/HMMWV_BrakeSimple jeep/Cherokee_{Chassis,Wheel,BrakeShafts} sedan/Sedan_{Chassis,Wheel,BrakeSimple} \
    duro/Duro_{Chassis,Wheel,BrakeShafts} kraz/Kraz_tractor_{Chassis,Wheel,Brake} kraz/Kraz_trailer_{Chassis,Wheel,Brake} \
    mtv/FMTV_{ChassisFront,Wheel,BrakeSimple,BrakeShafts} mtv/{LMTV,MTV}_ChassisRear \
    unimog/U401_{Chassis,Wheel,BrakeSimple,BrakeShafts} \
    citybus/CityBus_BrakeShafts hmmwv/brake/HMMWV_BrakeShafts man/MAN_{5t,7t,10t}_Chassis \
    man/MAN_5t_{Wheel,BrakeSimple,BrakeShafts} mrole/mrole_{Chassis,Wheel,BrakeSimple,BrakeShafts} \
    uaz/UAZBUS_{Chassis,Wheel,BrakeSimple,BrakeShafts}; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
