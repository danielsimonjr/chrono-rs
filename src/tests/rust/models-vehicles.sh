#!/usr/bin/env bash
# Usage: bash models-vehicles.sh BUILD OUT
# Reads the wheeled vehicle classes of chrono_models/vehicle that the port
# readers express and writes into OUT:
#  - models.tsv: each vehicle as the keys of the WheeledVehicle template (the
#    trailer as WheeledTrailer), whose Input File keys name the part classes of
#    the other tables (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/vehicles.tsv. The part names of variants 0 to 4
#    are checked against the compiled subsystems with dynamic_cast; those of
#    variants 5 to 11 are the class names of the compiled subsystems (C++ type
#    without its namespace). Locations, the wheel separation and the steering
#    limits come from the getters. Where a compiled vehicle contradicts its
#    documentation, the description holds the documented value and a compiled
#    row (models-doc.h) holds the compiled value:
#    - Duro_Vehicle, U401_Vehicle and UAZBUS_Vehicle drive the suspension
#      indexes [1, 1] (Duro_Vehicle.cpp, U401_Vehicle.cpp,
#      UAZBUS_Vehicle.cpp:125-127): both differentials of the 4WD driveline on
#      the rear axle. The description holds the front and rear axles [0, 1]
#      that a 4WD driveline drives.
#    - Duro_Vehicle and U401_Vehicle return a wheelbase of 2.3 m with the axles
#      3.88 m and 1.72 m apart, mrole_VehicleReduced returns 4.225 m (the
#      comment of mrole_Vehicle.h names the four-axle mrole) with the axles
#      3.378 m apart. The description holds the axle distance. Variants 5 to
#      11 apply this rule where GetWheelbase and the axle distance differ by
#      more than 1 %; the others keep GetWheelbase (HMMWV 3.378 m with the
#      axles 3.37793 m apart).
#    - UAZBUS_Vehicle puts the front brake classes on the rear axle
#      (UAZBUS_Vehicle.cpp:89-90, 95-96); the description has
#      UAZBUS_BrakeSimpleRear or UAZBUS_BrakeShaftsRear there, as
#      UAZBUS_SAEVehicle does.
#  - vehicles.csv: one row per variant, in two layouts.
#    Variants 0 to 4, after Initialize at (0, 0, 0.5) without tires: variant,
#    axle count, mass [kg] (ChVehicle::GetMass; for the trailer the masses of
#    the bodies it adds), mass of every body the vehicle adds to the system
#    [kg], center of mass of the main chassis xyz [m], wheelbase [m]
#    (GetWheelbase), minimum turning radius [m], maximum steering angle [rad],
#    the two driven suspension indexes as compiled (0 padded), then per axle
#    (three, zero padded) the left and right spindle positions xyz [m]
#    (30 columns).
#    Variants 5 to 11, after Initialize at the origin: variant, total mass of
#    the bodies of the system [kg], wheelbase [m] (GetWheelbase), minimum
#    turning radius [m], maximum steering angle [rad], number of axles,
#    position xyz [m] of the steering link body, and the two driven axle
#    indexes as compiled (-1 for none) (11 columns).
#  - vehicles-wheels.csv: per wheel of variants 5 to 11: variant, axle, wheel
#    (0 left, 1 right, 2 outer left, 3 outer right), spindle position xyz [m]
#    of its side, wheel position xyz [m], kind of the brake of its side as
#    compiled (0 simple, 1 shafts) and its maximum torque [N.m].
#  - bodies.csv: every body that the vehicle adds to the system after
#    Initialize, in system order. Columns: variant (as vehicles.csv; 12 is
#    LMTV_Vehicle, which no reader takes), body index, mass [kg], 1 for a body
#    of the roll stabilizer that Duro_Vehicle::Initialize adds outside its
#    subsystems (rockers and rods) else 0, then ChVehicle::GetMass [kg].
# Variants:
#   0 Duro_Vehicle, 1 U401_Vehicle, 2 Kraz_tractor, 3 Kraz_trailer on the
#   Kraz_tractor of variant 2 (no wheelbase, steering or driveline),
#   4 MTV_Vehicle with the walking beam,
#   5 CityBus_Vehicle, simple brakes
#   6 HMMWV_VehicleFull, AWD, simple brakes, Pitman arm
#   7 HMMWV_VehicleFull, RWD, shaft brakes, rack and pinion
#   8 HMMWV_VehicleReduced, AWD, simple brakes, rack and pinion
#   9 mrole_VehicleReduced, AWD, simple brakes
#   10 UAZBUS_Vehicle, simple brakes
#   11 UAZBUS_Vehicle, shaft brakes
#   12 LMTV_Vehicle (bodies.csv only).
# Two names of the table are not C++ classes but other constructor arguments
# of one: HMMWV_VehicleFull_RWD_Shafts_RackPinion and UAZBUS_Vehicle_Shafts.
# LMTV_Vehicle and MTV_Vehicle with leaf springs are left out: no reader takes
# a torsion rear chassis with two plain axles, or leaf spring axles on a rear
# chassis. The roll stabilizer that Duro_Vehicle::Initialize adds (rockers and
# rods, 90 kg) belongs to no subsystem; it is the difference of the two mass
# columns of variant 0. The HMMWV double wishbones are built without tierod
# bodies, as in the table.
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
#include <stdexcept>
#include "models-doc.h"

#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/vehicle/duro/Duro_Vehicle.h"
#include "chrono_models/vehicle/duro/Duro_Chassis.h"
#include "chrono_models/vehicle/duro/Duro_RotaryArm.h"
#include "chrono_models/vehicle/duro/Duro_ToeBarDeDionAxle.h"
#include "chrono_models/vehicle/duro/Duro_DeDionAxle.h"
#include "chrono_models/vehicle/duro/Duro_Wheel.h"
#include "chrono_models/vehicle/duro/Duro_BrakeShafts.h"
#include "chrono_models/vehicle/duro/Duro_Driveline4WD.h"
#include "chrono_models/vehicle/unimog/U401_Vehicle.h"
#include "chrono_models/vehicle/unimog/U401_Chassis.h"
#include "chrono_models/vehicle/unimog/U401_RotaryArm.h"
#include "chrono_models/vehicle/unimog/U401_ToeBarPushPipeAxle.h"
#include "chrono_models/vehicle/unimog/U401_PushPipeAxle.h"
#include "chrono_models/vehicle/unimog/U401_Wheel.h"
#include "chrono_models/vehicle/unimog/U401_BrakeShafts.h"
#include "chrono_models/vehicle/unimog/U401_Driveline4WD.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Steering.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_FrontSuspension.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_RearSuspension.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Brake.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Driveline.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Suspension.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Brake.h"
#include "chrono_models/vehicle/mtv/MTV_Vehicle.h"
#include "chrono_models/vehicle/mtv/LMTV_Vehicle.h"
#include "chrono_models/vehicle/mtv/FMTV_ChassisFront.h"
#include "chrono_models/vehicle/mtv/MTV_ChassisRear.h"
#include "chrono_models/vehicle/mtv/MTV_Balancer.h"
#include "chrono_models/vehicle/mtv/FMTV_RotaryArm.h"
#include "chrono_models/vehicle/mtv/FMTV_ToebarLeafspringAxle.h"
#include "chrono_models/vehicle/mtv/MTV_Solid3LinkAxle1.h"
#include "chrono_models/vehicle/mtv/MTV_Solid3LinkAxle2.h"
#include "chrono_models/vehicle/mtv/FMTV_Wheel.h"
#include "chrono_models/vehicle/mtv/FMTV_BrakeSimple.h"
#include "chrono_models/vehicle/mtv/FMTV_Driveline4WD.h"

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

// Throw unless `p` holds a T: the description names the class T.
template <typename T, typename P>
static void is(const std::shared_ptr<P>& p, const char* name) {
    if (!std::dynamic_pointer_cast<T>(p))
        throw std::runtime_error(std::string("the subsystem is not a ") + name);
}
#define IS(T, p) is<T>(p, #T)

static double body_mass(ChSystem& sys) {
    double m = 0;
    for (auto& b : sys.GetBodies())
        m += b->GetMass();
    return m;
}

// One axle: suspension, location from the getter, wheels (twin wheels with their separation), brakes.
template <typename S, typename W, typename B>
static void axle(Doc& d, int i, ChAxle& a, const std::string& s, const std::string& w, const std::string& b, int steering,
                 bool rear_chassis = false) {
    is<S>(a.m_suspension, s.c_str());
    for (auto& wheel : a.m_wheels)
        is<W>(wheel, w.c_str());
    is<B>(a.m_brake_left, b.c_str());
    is<B>(a.m_brake_right, b.c_str());
    const std::string k = "Axles[" + std::to_string(i) + "]|";
    d.s(k + "Suspension Input File", s);
    d.v3(k + "Suspension Location", a.m_suspension->GetRelPosition());
    if (steering >= 0)
        d.n(k + "Steering Index", steering);
    if (rear_chassis) {
        // On the first rear chassis and the first subchassis (the walking beam).
        d.n(k + "Chassis Index", 0);
        d.n(k + "Subchassis Index", 0);
    }
    if (a.m_wheels.size() == 4) {
        d.n(k + "Wheel Separation", a.m_wheels[2]->m_offset - a.m_wheels[0]->m_offset);
        for (const char* side : {"Left Inside", "Right Inside", "Left Outside", "Right Outside"})
            d.s(k + side + " Wheel Input File", w);
    } else {
        d.s(k + "Left Wheel Input File", w);
        d.s(k + "Right Wheel Input File", w);
    }
    d.s(k + "Left Brake Input File", b);
    d.s(k + "Right Brake Input File", b);
}

static void steering(Doc& d, ChSteering& s, const std::string& name) {
    d.s("Steering Subsystems[0]|Input File", name);
    d.v3("Steering Subsystems[0]|Location", s.GetRelTransform().GetPos());
    const ChQuaternion<> q = s.GetRelTransform().GetRot();
    d.v("Steering Subsystems[0]|Orientation", {q.e0(), q.e1(), q.e2(), q.e3()});
}

static void limits(Doc& d, ChWheeledVehicle& v) {
    d.n("Wheelbase", v.GetWheelbase());
    d.n("Minimum Turning Radius", v.GetMinTurningRadius());
    d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
}

static void driveline(Doc& d, const std::string& name, std::vector<double> driven) {
    d.s("Driveline|Input File", name);
    d.v("Driveline|Suspension Indexes", driven);
}

static std::ofstream csv;
static std::ofstream bodies;
static int variant = 0;

// The bodies of `sys` from index `first`, with the mass `mass` that GetMass reports.
static void body_rows(int v, ChSystem& sys, size_t first, double mass) {
    const auto& list = sys.GetBodies();
    for (size_t i = first; i < list.size(); i++) {
        const std::string& n = list[i]->GetName();
        const bool outside = n == "rockerL" || n == "rockerR" || n == "frontRodL" || n == "frontRodR" || n == "rearRodL" ||
                             n == "rearRodR";
        bodies << v << ',' << i - first << ',' << list[i]->GetMass() << ',' << outside << ',' << mass << '\n';
    }
}

static void row(size_t axles, double mass, double added, const ChVector3d& chassis, double wheelbase, double radius, double angle,
                std::vector<int> driven, const std::vector<ChVector3d>& spindles) {
    csv << variant++ << ',' << axles << ',' << mass << ',' << added << ',' << chassis.x() << ',' << chassis.y() << ','
        << chassis.z() << ',' << wheelbase << ',' << radius << ',' << angle;
    driven.resize(2, 0);
    csv << ',' << driven[0] << ',' << driven[1];
    for (size_t i = 0; i < 6; i++) {
        const ChVector3d p = i < spindles.size() ? spindles[i] : ChVector3d(0);
        csv << ',' << p.x() << ',' << p.y() << ',' << p.z();
    }
    csv << '\n';
}

static std::vector<ChVector3d> spindles(const std::vector<std::shared_ptr<ChAxle>>& axles) {
    std::vector<ChVector3d> p;
    for (auto& a : axles)
        for (auto side : {LEFT, RIGHT})
            p.push_back(a->m_suspension->GetSpindlePos(side));
    return p;
}

static void vehicle_row(ChWheeledVehicle& v) {
    body_rows(variant, *v.GetSystem(), 0, v.GetMass());
    row(v.GetNumberAxles(), v.GetMass(), body_mass(*v.GetSystem()), v.GetChassisBody()->GetFrameCOMToAbs().GetPos(), v.GetWheelbase(),
        v.GetMinTurningRadius(), v.GetMaxSteeringAngle(), v.GetDriveline()->GetDrivenAxleIndexes(), spindles(v.GetAxles()));
}

static const ChCoordsys<> origin(ChVector3d(0, 0, 0.5), QUNIT);

// A two-axle vehicle with a rotary arm and a 4WD shaft driveline (Duro, U401).
template <typename V, typename C, typename R, typename F, typename A, typename W, typename B, typename D>
static void two_axle(std::ostream& table, const std::string& vehicle, const std::string& p, const std::string& front,
                     const std::string& rear) {
    V v(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
    v.Initialize(origin, 0);
    Doc d;
    modeldoc::header(d, vehicle, p + "_Vehicle", "Vehicle", "WheeledVehicle");
    is<C>(v.GetChassis(), (p + "_Chassis").c_str());
    d.s("Chassis|Input File", p + "_Chassis");
    axle<F, W, B>(d, 0, *v.GetAxle(0), front, p + "_Wheel", p + "_BrakeShafts", 0);
    axle<A, W, B>(d, 1, *v.GetAxle(1), rear, p + "_Wheel", p + "_BrakeShafts", -1);
    is<R>(v.GetSteering(0), (p + "_RotaryArm").c_str());
    steering(d, *v.GetSteering(0), p + "_RotaryArm");
    d.n("Wheelbase", v.GetAxle(0)->m_suspension->GetRelPosition().x() - v.GetAxle(1)->m_suspension->GetRelPosition().x());
    d.compiled("Wheelbase", 'n', {v.GetWheelbase()});
    d.n("Minimum Turning Radius", v.GetMinTurningRadius());
    d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
    is<D>(v.GetDriveline(), (p + "_Driveline4WD").c_str());
    driveline(d, p + "_Driveline4WD", {0, 1});
    const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
    d.compiled("Driveline|Suspension Indexes", 'v', std::vector<double>(driven.begin(), driven.end()));
    d.tsv(table);
    vehicle_row(v);
}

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
    std::ofstream table(dir + "/models.tsv");
    csv.open(dir + "/vehicles.csv");
    bodies.open(dir + "/bodies.csv");
    bodies << std::setprecision(17);
    csv << std::setprecision(17);
    two_axle<duro::Duro_Vehicle, duro::Duro_Chassis, duro::Duro_RotaryArm, duro::Duro_ToeBarDeDionAxle, duro::Duro_DeDionAxle,
             duro::Duro_Wheel, duro::Duro_BrakeShafts, duro::Duro_Driveline4WD>(table, "duro", "Duro", "Duro_ToeBarDeDionAxle",
                                                                                 "Duro_DeDionAxle");
    two_axle<unimog::U401_Vehicle, unimog::U401_Chassis, unimog::U401_RotaryArm, unimog::U401_ToeBarPushPipeAxle,
             unimog::U401_PushPipeAxle, unimog::U401_Wheel, unimog::U401_BrakeShafts, unimog::U401_Driveline4WD>(
        table, "unimog", "U401", "U401_ToeBarPushPipeAxle", "U401_PushPipeAxle");
    {
        using namespace kraz;
        Kraz_tractor v(false, CollisionType::NONE, ChContactMethod::NSC);
        v.Initialize(origin, 0);
        Doc d;
        modeldoc::header(d, "kraz", "Kraz_tractor", "Vehicle", "WheeledVehicle");
        IS(Kraz_tractor_Chassis, v.GetChassis());
        d.s("Chassis|Input File", "Kraz_tractor_Chassis");
        axle<Kraz_tractor_FrontSuspension, Kraz_tractor_Wheel, Kraz_tractor_Brake>(
            d, 0, *v.GetAxle(0), "Kraz_tractor_FrontSuspension", "Kraz_tractor_Wheel", "Kraz_tractor_Brake", 0);
        for (int i : {1, 2})
            axle<Kraz_tractor_RearSuspension, Kraz_tractor_Wheel, Kraz_tractor_Brake>(
                d, i, *v.GetAxle(i), "Kraz_tractor_RearSuspension", "Kraz_tractor_Wheel", "Kraz_tractor_Brake", -1);
        IS(Kraz_tractor_Steering, v.GetSteering(0));
        steering(d, *v.GetSteering(0), "Kraz_tractor_Steering");
        limits(d, v);
        IS(Kraz_tractor_Driveline, v.GetDriveline());
        const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
        driveline(d, "Kraz_tractor_Driveline", std::vector<double>(driven.begin(), driven.end()));
        d.tsv(table);
        vehicle_row(v);

        const double before = body_mass(*v.GetSystem());
        const size_t count = v.GetSystem()->GetBodies().size();
        Kraz_trailer t(v.GetSystem());
        t.Initialize(v.GetChassis());
        const double added = body_mass(*v.GetSystem()) - before;
        Doc e;
        modeldoc::header(e, "kraz", "Kraz_trailer", "Trailer", "WheeledTrailer");
        IS(Kraz_trailer_Chassis, t.GetChassis());
        e.s("Chassis|Input File", "Kraz_trailer_Chassis");
        e.s("Connector|Input File", "Kraz_trailer_Connector");
        for (int i : {0, 1, 2})
            axle<Kraz_trailer_Suspension, Kraz_trailer_Wheel, Kraz_trailer_Brake>(
                e, i, *t.GetAxles()[i], "Kraz_trailer_Suspension", "Kraz_trailer_Wheel", "Kraz_trailer_Brake", -1);
        e.tsv(table);
        body_rows(variant, *v.GetSystem(), count, added);
        row(t.GetAxles().size(), added, added, t.GetChassis()->GetBody()->GetFrameCOMToAbs().GetPos(), 0, 0, 0, {}, spindles(t.GetAxles()));
    }
    {
        using namespace fmtv;
        MTV_Vehicle v(false, true, BrakeType::SIMPLE, ChContactMethod::NSC);
        v.Initialize(origin, 0);
        Doc d;
        modeldoc::header(d, "mtv", "MTV_Vehicle", "Vehicle", "WheeledVehicle");
        IS(FMTV_ChassisFront, v.GetChassis());
        d.s("Chassis|Input File", "FMTV_ChassisFront");
        IS(MTV_ChassisRear, v.GetChassisRear(0));
        d.s("Rear Chassis[0]|Input File", "MTV_ChassisRear");
        d.s("Rear Chassis[0]|Connector Input File", "MTV_ChassisConnector");
        d.n("Rear Chassis[0]|Chassis Index", -1);
        IS(MTV_Balancer, v.GetSubchassis(0));
        d.s("Subchassis[0]|Input File", "MTV_Balancer");
        d.v3("Subchassis[0]|Subchassis Location", v.GetSubchassis(0)->GetLocation());
        d.n("Subchassis[0]|Chassis Index", 0);
        axle<FMTV_ToebarLeafspringAxle, FMTV_Wheel, FMTV_BrakeSimple>(d, 0, *v.GetAxle(0), "FMTV_ToebarLeafspringAxle", "FMTV_Wheel",
                                                                     "FMTV_BrakeSimple", 0);
        axle<MTV_Solid3LinkAxle1, FMTV_Wheel, FMTV_BrakeSimple>(d, 1, *v.GetAxle(1), "MTV_Solid3LinkAxle1", "FMTV_Wheel",
                                                               "FMTV_BrakeSimple", -1, true);
        axle<MTV_Solid3LinkAxle2, FMTV_Wheel, FMTV_BrakeSimple>(d, 2, *v.GetAxle(2), "MTV_Solid3LinkAxle2", "FMTV_Wheel",
                                                               "FMTV_BrakeSimple", -1, true);
        IS(FMTV_RotaryArm, v.GetSteering(0));
        steering(d, *v.GetSteering(0), "FMTV_RotaryArm");
        limits(d, v);
        IS(FMTV_Driveline4WD, v.GetDriveline());
        const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
        driveline(d, "FMTV_Driveline4WD", std::vector<double>(driven.begin(), driven.end()));
        d.tsv(table);
        vehicle_row(v);
    }
    // CityBus, HMMWV, mrole and UAZBUS, after the classes above, at the origin.
    std::ofstream wheels(dir + "/vehicles-wheels.csv");
    wheels << std::setprecision(17);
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
            // UAZBUS_Vehicle.cpp:89-90 and 95-96 put the front brake classes
            // (1600 N.m) on the rear axle, where UAZBUS_SAEVehicle has the rear
            // classes (1500 N.m). The description holds the rear classes, the
            // documented default, and a compiled row the class built.
            const char* sides[2] = {"Left", "Right"};
            const std::string built[2] = {cls(a->m_brake_left), cls(a->m_brake_right)};
            for (int sd = 0; sd < 2; sd++) {
                const std::string& b = built[sd];
                const std::string key = k + sides[sd] + " Brake Input File";
                if (i == 1 && b.rfind("UAZBUS_Brake", 0) == 0 && b.size() > 5 && b.compare(b.size() - 5, 5, "Front") == 0) {
                    d.s(key, b.substr(0, b.size() - 5) + "Rear");
                    d.compiled_s(key, b);
                } else {
                    d.s(key, b);
                }
            }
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
        const double distance = axles.front()->m_suspension->GetRelPosition().x() - axles.back()->m_suspension->GetRelPosition().x();
        if (std::abs(v.GetWheelbase() - distance) > 0.01 * distance) {
            d.n("Wheelbase", distance);
            d.compiled("Wheelbase", 'n', {v.GetWheelbase()});
        } else {
            d.n("Wheelbase", v.GetWheelbase());
        }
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
        // axle in order, which the readers require (strictly increasing), and a
        // compiled row the compiled indexes.
        if (!std::is_sorted(driven.begin(), driven.end(), std::less_equal<double>())) {
            std::vector<double> documented(driven.size());
            for (size_t i = 0; i < driven.size(); i++)
                documented[i] = (double)i;
            d.v("Driveline|Suspension Indexes", documented);
            d.compiled("Driveline|Suspension Indexes", 'v', driven);
        } else {
            d.v("Driveline|Suspension Indexes", driven);
        }
        d.tsv(table);
        body_rows(variant, *v.GetSystem(), 0, v.GetMass());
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
    {
        fmtv::LMTV_Vehicle v(false, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
        v.Initialize(origin, 0);
        body_rows(12, *v.GetSystem(), 0, v.GetMass());
    }
    if (!table || !csv || !bodies || !wheels)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/duro/*.cpp "$models"/unimog/*.cpp "$models"/kraz/*.cpp "$models"/mtv/*.cpp "$models"/mtv/*/*.cpp; do
    case "$f" in */Duro.cpp | */U401.cpp | */Kraz.cpp | */LMTV.cpp | */MTV.cpp) ;; *) sources+=("$f") ;; esac
done
sources+=("$models"/citybus/CityBus_{Vehicle,Chassis,Wheel,BrakeSimple,BrakeShafts,RotaryArm,Driveline2WD}.cpp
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
"$tmp/reference" "$out" > "$tmp/log.txt"
