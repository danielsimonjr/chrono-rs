#!/usr/bin/env bash
# Usage: bash models-vehicles.sh BUILD OUT
# Reads the wheeled vehicle classes of chrono_models/vehicle that a port
# reader expresses (Duro_Vehicle, U401_Vehicle, Kraz_tractor, Kraz_trailer and
# MTV_Vehicle with the walking beam) and writes into OUT:
#  - models.tsv: each vehicle as the keys of the WheeledVehicle template (the
#    trailer as WheeledTrailer), whose Input File keys name the part classes of
#    the other tables (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/vehicles.tsv. The part names are checked against
#    the compiled subsystems with dynamic_cast; locations, the wheel separation
#    and the steering limits come from the getters. Duro_Vehicle and
#    U401_Vehicle drive the suspension indexes [1, 1] and return a wheelbase of
#    2.3 m with the axles 3.88 m and 1.72 m apart; the description holds the
#    front and rear axles [0, 1] that a 4WD driveline drives and the axle
#    distance, compiled rows (models-doc.h) hold the compiled values, and the
#    CSV holds the compiled indexes and GetWheelbase.
#  - vehicles.csv: the vehicle after Initialize at (0, 0, 0.5) without tires.
#    Columns: variant, axle count, mass [kg] (ChVehicle::GetMass; for the
#    trailer the masses of the bodies it adds), mass of every body the vehicle
#    adds to the system [kg], center of mass of the main chassis xyz [m], wheelbase
#    [m], minimum turning radius [m], maximum steering angle [rad], the two
#    driven suspension indexes as compiled, then per axle (three, zero padded)
#    the left and right spindle positions xyz [m]. Variants: 0 Duro_Vehicle,
#    1 U401_Vehicle, 2 Kraz_tractor, 3 Kraz_trailer on the Kraz_tractor of
#    variant 2 (no wheelbase, steering or driveline), 4 MTV_Vehicle.
#  - bodies.csv: every body that the vehicle adds to the system after
#    Initialize, in system order. Columns: variant (as vehicles.csv; 5 is
#    LMTV_Vehicle, which no reader takes), body index, mass [kg], 1 for a body
#    of the roll stabilizer that Duro_Vehicle::Initialize adds outside its
#    subsystems (rockers and rods) else 0, then ChVehicle::GetMass [kg].
# LMTV_Vehicle and MTV_Vehicle with leaf springs are left out: no reader takes
# a torsion rear chassis with two plain axles, or leaf spring axles on a rear
# chassis. The roll stabilizer that Duro_Vehicle::Initialize adds (rockers and
# rods, 90 kg) belongs to no subsystem; it is the difference of the two mass
# columns of variant 0.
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
#include <cmath>
#include <fstream>
#include <iomanip>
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
    {
        fmtv::LMTV_Vehicle v(false, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
        v.Initialize(origin, 0);
        body_rows(5, *v.GetSystem(), 0, v.GetMass());
    }
    if (!table || !csv || !bodies)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/duro/*.cpp "$models"/unimog/*.cpp "$models"/kraz/*.cpp "$models"/mtv/*.cpp "$models"/mtv/*/*.cpp; do
    case "$f" in */Duro.cpp | */U401.cpp | */Kraz.cpp | */LMTV.cpp | */MTV.cpp) ;; *) sources+=("$f") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" > "$tmp/log.txt"
