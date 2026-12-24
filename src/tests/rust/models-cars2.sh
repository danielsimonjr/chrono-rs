#!/usr/bin/env bash
# Usage: bash models-cars2.sh BUILD OUT
# Reads the subsystem classes of the BMW E90, Gator, Jeep Cherokee and G500
# models of chrono_models/vehicle that no other table holds, and writes into OUT:
#  - FAMILY.tsv for each model folder (bmw, ...): their parameters, as the JSON
#    keys of the matching template (see models-doc.h for the columns). These are
#    rust/src/vehicle_models/FAMILY.tsv. Springs and dampers are written with
#    models-tsda.h; a DegressiveDamperForce, which no C++ JSON template reads,
#    takes the port keys "Damping Coefficient Compression", "Damping
#    Coefficient Expansion", "Degressivity Compression" and "Degressivity
#    Expansion" of rust/src/tsda.rs. jeep.tsv also holds Cherokee_Vehicle after
#    Initialize: its part classes, the axle and steering locations, wheelbase,
#    turning radius, steering angle and driven axles.
#  - cars2.csv: the values of each class from its getters, one row per class:
#    variant, kind, then the values of the kind:
#      kind 0 AntirollBarRSD (10): arm mass [kg], arm inertia xyz [kg.m2], arm
#        length, width and radius [m], droplink height [m], spring coefficient
#        [N.m/rad], damping coefficient [N.m.s/rad];
#      kind 1 MacPhersonStrut (69): spindle mass, COM xyz, inertia xyz, radius,
#        width; upright mass, COM, inertia, radius; control arm mass, COM,
#        inertia, radius, chassis front, chassis back and upright points;
#        strut mass, inertia, radius; tierod bodies flag (1 or 0), tierod mass,
#        radius, inertia; tierod chassis and upright points, spring chassis
#        and upright points, shock chassis and upright points; axle inertia,
#        camber and toe [rad], spring and shock rest lengths [m], GetTrack [m];
#      kind 2 SingleWishbone (55): spindle mass, COM, inertia, radius, width;
#        upright mass, COM, moments and products of inertia, radius; control
#        arm mass, COM, moments, products, radius, chassis and upright points;
#        tierod chassis and upright points, shock chassis and arm points; axle
#        inertia, camber and toe [rad], shock rest length [m], spring and
#        damping coefficients of the linear spring-damper;
#      kind 3 RigidSuspension (10): spindle mass, COM, inertia, radius, width,
#        axle inertia;
#      kind 4 Gator_SimpleDriveline (2): driven axle count and the maximum
#        bias of its limited-slip differential (m_diff_bias); the template
#        name GatorCustomDriveline goes into the table as the port key
#        "Template Name" of a SimpleDrivelineXWD description, whose law is
#        that of the class with one driven axle.
#      kind 5 EngineShafts and kind 6 AutomaticTransmissionShafts: the numbers
#        of engine_values and transmission_values of models-powertrain.h
#        (their maps as a point count and the points);
#      kind 7 SolidAxle (117): spindle mass, COM, inertia, radius, width; axle
#        tube mass, COM, inertia, radius; knuckle mass, COM, inertia, radius,
#        lower and upper points; upper and lower links mass, COM, inertia,
#        radius, chassis and axle points; trackbar, tierod, draglink and bell
#        crank mass, inertia, radius, then the trackbar axle and chassis
#        points, the tierod knuckle point, the draglink chassis and bell crank
#        points, the bell crank tierod and axle points; spring and shock
#        chassis and axle points; axle inertia, camber and toe [rad], spring
#        and shock rest lengths [m];
#      kind 8 LeafspringAxle (34): spindle mass, COM, inertia, radius, width;
#        axle tube mass, COM, inertia, radius; spring and shock chassis and
#        axle points; axle inertia, camber and toe, spring and shock rest
#        lengths;
#      kind 9 RigidPanhardAxle (58): spindle and axle tube as kind 8; Panhard
#        rod mass, inertia, radius; anti-roll bar mass, inertia, radius,
#        rotational stiffness and damping; Panhard rod axle and chassis points,
#        anti-roll bar axle and chassis points; then the elements as kind 8;
#      kind 10 ToeBarRigidPanhardAxle (91): kind 9 before the elements, then
#        knuckle mass, COM, inertia, radius, lower, upper and draglink points;
#        tierod mass, inertia, radius, knuckle point; draglink mass, inertia,
#        radius, chassis point; then the elements as kind 8;
#      kind 11 SolidAxle without trackbar (106): kind 7 without the trackbar
#        mass, inertia, radius and points: CityBus_SolidAxleFront and Rear
#        declare no trackbar (see WithoutTrackbar below), and their tables
#        hold a SolidAxle description without the Trackbar object.
#    Variants: 0 BMW_E90_AntiRollBarFront, 1 BMW_E90_AntiRollBarRear, 2
#    BMW_E90_MacPhersonStrut, 3 Gator_SingleWishbone, 4 Gator_RigidSuspension,
#    5 Gator_SimpleDriveline, 6 Cherokee_EngineShafts, 7
#    Cherokee_AutomaticTransmissionShafts, 8 Cherokee_SolidAxleFront, 9
#    Cherokee_SolidAxleRear, 10 CityBus_SolidAxleFront, 11 CityBus_SolidAxleRear,
#    12 G500_FrontAxle, 13 G500_RearAxle.
#  - cars2-driveline.csv: Gator_SimpleDriveline::Synchronize on two axle
#    shafts: case, left and right shaft speeds [rad/s], driveshaft torque
#    [N.m], then GetOutputDriveshaftSpeed [rad/s], GetSpindleTorque of the
#    left and right spindle of the driven axle (1) and of the left spindle of
#    axle 0 [N.m]. Cases 0 to 15 sweep the speed difference across the bias
#    ramp (0.25 to 0.5 rad/s), sign changes, zero speed and negative torque;
#    case 16 calls Disconnect after case 15 and synchronizes again.
#  - cars2-forces.csv: forces [N] of the spring and shock functors, positive
#    in extension as ChLinkTSDA applies them: variant, element (0 spring, 1
#    shock), length [m], velocity [m/s], force. Springs at rest from 0.2 m
#    below to 0.2 m above their free length in steps of 0.025 m (lengths
#    under 0.01 m left out), past both stops and stop curve ends; shocks at
#    0.4 m and the speeds -2 to 2 m/s in steps of 0.25 and at -15 and 15 m/s.
#  - cars2-vehicle.csv: Cherokee_Vehicle after Initialize, one row: the
#    suspension locations of axles 0 and 1 [m], the steering location [m]
#    and orientation (quaternion), GetWheelbase [m], GetMinTurningRadius [m],
#    GetMaxSteeringAngle [rad], GetNumberAxles, the number of driven axles
#    and their indexes.
#    The program checks that the part classes named in jeep.tsv are those of
#    the compiled vehicle.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the values of the class and those of the C++
#    JSON template built from the exported keys (the damper port keys left
#    out, which only change the shock law).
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-cars2.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include "models-doc.h"
#include "models-tsda.h"
#include "models-powertrain.h"

#include "chrono_vehicle/wheeled_vehicle/antirollbar/AntirollBarRSD.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/MacPhersonStrut.h"
#include "chrono_models/vehicle/bmw/BMW_E90_AntiRollBarFront.h"
#include "chrono_models/vehicle/bmw/BMW_E90_AntiRollBarRear.h"
#include "chrono_models/vehicle/bmw/BMW_E90_MacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SingleWishbone.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidSuspension.h"
#include "chrono_models/vehicle/gator/Gator_SingleWishbone.h"
#include "chrono_models/vehicle/gator/Gator_RigidSuspension.h"
#include "chrono_models/vehicle/gator/Gator_SimpleDriveline.h"
#include "chrono_vehicle/powertrain/EngineShafts.h"
#include "chrono_vehicle/powertrain/AutomaticTransmissionShafts.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/LeafspringAxle.h"
#include "chrono_models/vehicle/jeep/Cherokee_EngineShafts.h"
#include "chrono_models/vehicle/jeep/Cherokee_AutomaticTransmissionStafts.h"
#include "chrono_models/vehicle/jeep/Cherokee_SolidAxleFront.h"
#include "chrono_models/vehicle/jeep/Cherokee_SolidAxleRear.h"
#include "chrono_models/vehicle/jeep/Cherokee_Vehicle.h"
#include "chrono_models/vehicle/jeep/Cherokee_Chassis.h"
#include "chrono_models/vehicle/jeep/Cherokee_Steering.h"
#include "chrono_models/vehicle/jeep/Cherokee_Wheel.h"
#include "chrono_models/vehicle/jeep/Cherokee_BrakeShafts.h"
#include "chrono_models/vehicle/jeep/Cherokee_Driveline4WD.h"
#include "chrono_models/vehicle/citybus/CityBus_SolidAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidPanhardAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarRigidPanhardAxle.h"
// The spring and shock functors of the G500 axles are local to their sources.
#include "chrono_models/vehicle/gclass/G500_FrontAxle.cpp"
#include "chrono_models/vehicle/gclass/G500_RearAxle.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// The damper keys of a linear, tabulated or degressive damper; the degressive
// one takes port keys unless the description is for the C++ template.
static void damper(Doc& d, const std::string& p, ChLinkTSDA::ForceFunctor* f, bool port) {
    if (auto* g = dynamic_cast<utils::DegressiveDamperForce*>(f)) {
        if (!port)
            return d.n(p + "|Damping Coefficient", g->m_c_compression);
        d.n(p + "|Damping Coefficient Compression", g->m_c_compression);
        d.n(p + "|Damping Coefficient Expansion", g->m_c_expansion);
        d.n(p + "|Degressivity Compression", g->m_degr_compression);
        d.n(p + "|Degressivity Expansion", g->m_degr_expansion);
        return;
    }
    modeldoc::damper(d, p, f);
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.insert(v.end(), {x.x(), x.y(), x.z()});
}

// ---- AntirollBarRSD
static Doc antiroll_doc(const std::string& vehicle, const std::string& name, ChAntirollBarRSD& a, bool) {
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

static std::vector<double> antiroll_values(ChAntirollBarRSD& a) {
    std::vector<double> v{a.getArmMass()};
    push(v, a.getArmInertia());
    for (double x : {a.getArmLength(), a.getArmWidth(), a.getArmRadius(), a.getDroplinkHeight(),
                     a.getSpringCoefficient(), a.getDampingCoefficient()})
        v.push_back(x);
    return v;
}

// ---- MacPhersonStrut
using M = ChMacPhersonStrut;
static Doc strut_doc(const std::string& vehicle, const std::string& name, M& x, bool port) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "MacPhersonStrut");
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(M::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Upright|Mass", x.getUprightMass());
    d.v3("Upright|COM", x.getLocation(M::UPRIGHT));
    d.v3("Upright|Inertia", x.getUprightInertia());
    d.n("Upright|Radius", x.getUprightRadius());
    d.n("Control Arm|Mass", x.getLCAMass());
    d.v3("Control Arm|COM", x.getLocation(M::LCA_CM));
    d.v3("Control Arm|Inertia", x.getLCAInertia());
    d.n("Control Arm|Radius", x.getLCARadius());
    d.v3("Control Arm|Location Chassis Front", x.getLocation(M::LCA_F));
    d.v3("Control Arm|Location Chassis Back", x.getLocation(M::LCA_B));
    d.v3("Control Arm|Location Upright", x.getLocation(M::LCA_U));
    if (x.getLCABushingData() || x.getTierodBushingData())
        throw std::runtime_error("bushings are not exported");
    d.n("Strut|Mass", x.getStrutMass());
    d.v3("Strut|Inertia", x.getStrutInertia());
    d.n("Strut|Radius", x.getStrutRadius());
    if (x.UseTierodBodies()) {
        d.n("Tierod|Mass", x.getTierodMass());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Inertia", x.getTierodInertia());
    }
    d.v3("Tierod|Location Chassis", x.getLocation(M::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(M::TIEROD_U));
    d.v3("Spring|Location Chassis", x.getLocation(M::SPRING_C));
    d.v3("Spring|Location Upright", x.getLocation(M::SPRING_U));
    // Stop curves other than those of enable_stops take the port keys of models-tsda.h.
    modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength());
    d.v3("Shock|Location Chassis", x.getLocation(M::SHOCK_C));
    d.v3("Shock|Location Upright", x.getLocation(M::SHOCK_U));
    damper(d, "Shock", x.getShockForceFunctor().get(), port);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static std::vector<double> strut_values(M& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(M::SPINDLE));
    push(v, x.getSpindleInertia());
    v.insert(v.end(), {x.getSpindleRadius(), x.getSpindleWidth(), x.getUprightMass()});
    push(v, x.getLocation(M::UPRIGHT));
    push(v, x.getUprightInertia());
    v.insert(v.end(), {x.getUprightRadius(), x.getLCAMass()});
    push(v, x.getLocation(M::LCA_CM));
    push(v, x.getLCAInertia());
    v.push_back(x.getLCARadius());
    for (auto p : {M::LCA_F, M::LCA_B, M::LCA_U})
        push(v, x.getLocation(p));
    v.push_back(x.getStrutMass());
    push(v, x.getStrutInertia());
    v.push_back(x.getStrutRadius());
    const bool bodies = x.UseTierodBodies();
    v.insert(v.end(), {bodies ? 1.0 : 0.0, bodies ? x.getTierodMass() : 0, bodies ? x.getTierodRadius() : 0});
    push(v, bodies ? x.getTierodInertia() : ChVector3d(0));
    for (auto p : {M::TIEROD_C, M::TIEROD_U, M::SPRING_C, M::SPRING_U, M::SHOCK_C, M::SHOCK_U})
        push(v, x.getLocation(p));
    v.insert(v.end(), {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength(),
                       x.getShockRestLength(), x.GetTrack()});
    return v;
}

// ---- SingleWishbone
using S = ChSingleWishbone;
static void arm(Doc& d, const std::string& p, double mass, const ChVector3d& com, const ChVector3d& moments,
                const ChVector3d& products, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|COM", com);
    d.v3(p + "|Moments of Inertia", moments);
    d.v3(p + "|Products of Inertia", products);
    d.n(p + "|Radius", radius);
}
static Doc single_doc(const std::string& vehicle, const std::string& name, S& x, bool) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "SingleWishbone");
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(S::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    arm(d, "Upright", x.getUprightMass(), x.getLocation(S::UPRIGHT), x.getUprightInertiaMoments(),
        x.getUprightInertiaProducts(), x.getUprightRadius());
    arm(d, "Control Arm", x.getCAMass(), x.getLocation(S::CA_CM), x.getCAInertiaMoments(), x.getCAInertiaProducts(),
        x.getCARadius());
    d.v3("Control Arm|Location Chassis", x.getLocation(S::CA_C));
    d.v3("Control Arm|Location Upright", x.getLocation(S::CA_U));
    if (x.UseTierodBodies() || x.getCABushingData() || x.getTierodBushingData())
        throw std::runtime_error("tierod bodies and bushings are not exported");
    d.v3("Tierod|Location Chassis", x.getLocation(S::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(S::TIEROD_U));
    d.v3("Shock|Location Chassis", x.getLocation(S::STRUT_C));
    d.v3("Shock|Location Arm", x.getLocation(S::STRUT_A));
    auto* f = dynamic_cast<utils::LinearSpringDamperForce*>(x.getShockForceFunctor().get());
    if (!f)
        throw std::runtime_error("unexpected shock functor");
    d.n("Shock|Free Length", x.getShockRestLength());
    d.n("Shock|Spring Coefficient", f->m_k);
    d.n("Shock|Damping Coefficient", f->m_c);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static std::vector<double> single_values(S& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(S::SPINDLE));
    push(v, x.getSpindleInertia());
    v.insert(v.end(), {x.getSpindleRadius(), x.getSpindleWidth(), x.getUprightMass()});
    push(v, x.getLocation(S::UPRIGHT));
    push(v, x.getUprightInertiaMoments());
    push(v, x.getUprightInertiaProducts());
    v.insert(v.end(), {x.getUprightRadius(), x.getCAMass()});
    push(v, x.getLocation(S::CA_CM));
    push(v, x.getCAInertiaMoments());
    push(v, x.getCAInertiaProducts());
    v.push_back(x.getCARadius());
    for (auto p : {S::CA_C, S::CA_U, S::TIEROD_C, S::TIEROD_U, S::STRUT_C, S::STRUT_A})
        push(v, x.getLocation(p));
    auto* f = dynamic_cast<utils::LinearSpringDamperForce*>(x.getShockForceFunctor().get());
    v.insert(v.end(), {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getShockRestLength(),
                       f ? f->m_k : NAN, f ? f->m_c : NAN});
    return v;
}

// ---- RigidSuspension
static Doc rigid_doc(const std::string& vehicle, const std::string& name, ChRigidSuspension& x, bool) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "RigidSuspension");
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(ChRigidSuspension::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static std::vector<double> rigid_values(ChRigidSuspension& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(ChRigidSuspension::SPINDLE));
    push(v, x.getSpindleInertia());
    v.insert(v.end(), {x.getSpindleRadius(), x.getSpindleWidth(), x.getAxleInertia()});
    return v;
}

// ---- SolidAxle and LeafspringAxle
template <class A>
static void spindle_tube(Doc& d, A& x) {
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(A::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle Tube|Mass", x.getAxleTubeMass());
    d.v3("Axle Tube|COM", x.getAxleTubeCOM());
    d.v3("Axle Tube|Inertia", x.getAxleTubeInertia());
    d.n("Axle Tube|Radius", x.getAxleTubeRadius());
}
template <class A>
static void spindle_tube_values(std::vector<double>& v, A& x) {
    v.push_back(x.getSpindleMass());
    push(v, x.getLocation(A::SPINDLE));
    push(v, x.getSpindleInertia());
    v.insert(v.end(), {x.getSpindleRadius(), x.getSpindleWidth(), x.getAxleTubeMass()});
    push(v, x.getAxleTubeCOM());
    push(v, x.getAxleTubeInertia());
    v.push_back(x.getAxleTubeRadius());
}
template <class A>
static void elements(Doc& d, A& x, bool port) {
    d.v3("Spring|Location Chassis", x.getLocation(A::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(A::SPRING_A));
    // Stop curves other than those of enable_stops take the port keys of models-tsda.h.
    modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength());
    d.v3("Shock|Location Chassis", x.getLocation(A::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(A::SHOCK_A));
    damper(d, "Shock", x.getShockForceFunctor().get(), port);
    d.n("Axle|Inertia", x.getAxleInertia());
}
template <class A>
static void element_values(std::vector<double>& v, A& x) {
    for (auto p : {A::SPRING_C, A::SPRING_A, A::SHOCK_C, A::SHOCK_A})
        push(v, x.getLocation(p));
    v.insert(v.end(), {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength(),
                       x.getShockRestLength()});
}

using SA = ChSolidAxle;
static void link(Doc& d, const std::string& p, double mass, const ChVector3d& inertia, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|Inertia", inertia);
    d.n(p + "|Radius", radius);
}
static Doc solid_doc(const std::string& vehicle, const std::string& name, SA& x, bool port, bool trackbar = true) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "SolidAxle");
    spindle_tube(d, x);
    d.n("Knuckle|Mass", x.getKnuckleMass());
    d.v3("Knuckle|COM", x.getLocation(SA::KNUCKLE_CM));
    d.v3("Knuckle|Inertia", x.getKnuckleInertia());
    d.n("Knuckle|Radius", x.getKnuckleRadius());
    d.v3("Knuckle|Location Lower", x.getLocation(SA::KNUCKLE_L));
    d.v3("Knuckle|Location Upper", x.getLocation(SA::KNUCKLE_U));
    d.n("Upper Link|Mass", x.getULMass());
    d.v3("Upper Link|COM", x.getLocation(SA::UL_CM));
    d.v3("Upper Link|Inertia", x.getULInertia());
    d.n("Upper Link|Radius", x.getULRadius());
    d.v3("Upper Link|Location Chassis", x.getLocation(SA::UL_C));
    d.v3("Upper Link|Location Axle", x.getLocation(SA::UL_A));
    d.n("Lower Link|Mass", x.getLLMass());
    d.v3("Lower Link|COM", x.getLocation(SA::LL_CM));
    d.v3("Lower Link|Inertia", x.getLLInertia());
    d.n("Lower Link|Radius", x.getLLRadius());
    d.v3("Lower Link|Location Chassis", x.getLocation(SA::LL_C));
    d.v3("Lower Link|Location Axle", x.getLocation(SA::LL_A));
    if (trackbar) {
        link(d, "Trackbar", x.getTrackbarMass(), x.getTrackbarInertia(), x.getTrackbarRadius());
        d.v3("Trackbar|Location Axle", x.getLocation(SA::TRACKBAR_A));
        d.v3("Trackbar|Location Chassis", x.getLocation(SA::TRACKBAR_C));
    }
    link(d, "Tierod", x.getTierodMass(), x.getTierodInertia(), x.getTierodRadius());
    d.v3("Tierod|Location Knuckle", x.getLocation(SA::TIEROD_K));
    link(d, "Draglink", x.getDraglinkMass(), x.getDraglinkInertia(), x.getDraglinkRadius());
    d.v3("Draglink|Location Chassis", x.getLocation(SA::DRAGLINK_C));
    d.v3("Draglink|Location Bell Crank", x.getLocation(SA::BELLCRANK_DRAGLINK));
    link(d, "Bell Crank", x.getBellCrankMass(), x.getBellCrankInertia(), x.getBellCrankRadius());
    d.v3("Bell Crank|Location Tierod", x.getLocation(SA::BELLCRANK_TIEROD));
    d.v3("Bell Crank|Location Axle", x.getLocation(SA::BELLCRANK_AXLE));
    elements(d, x, port);
    return d;
}

static std::vector<double> solid_values(SA& x, bool trackbar = true) {
    std::vector<double> v;
    spindle_tube_values(v, x);
    v.push_back(x.getKnuckleMass());
    push(v, x.getLocation(SA::KNUCKLE_CM));
    push(v, x.getKnuckleInertia());
    v.push_back(x.getKnuckleRadius());
    push(v, x.getLocation(SA::KNUCKLE_L));
    push(v, x.getLocation(SA::KNUCKLE_U));
    for (int upper : {1, 0}) {
        v.push_back(upper ? x.getULMass() : x.getLLMass());
        push(v, x.getLocation(upper ? SA::UL_CM : SA::LL_CM));
        push(v, upper ? x.getULInertia() : x.getLLInertia());
        v.push_back(upper ? x.getULRadius() : x.getLLRadius());
        push(v, x.getLocation(upper ? SA::UL_C : SA::LL_C));
        push(v, x.getLocation(upper ? SA::UL_A : SA::LL_A));
    }
    auto body = [&](double m, const ChVector3d& i, double r) {
        v.push_back(m);
        push(v, i);
        v.push_back(r);
    };
    if (trackbar)
        body(x.getTrackbarMass(), x.getTrackbarInertia(), x.getTrackbarRadius());
    body(x.getTierodMass(), x.getTierodInertia(), x.getTierodRadius());
    body(x.getDraglinkMass(), x.getDraglinkInertia(), x.getDraglinkRadius());
    body(x.getBellCrankMass(), x.getBellCrankInertia(), x.getBellCrankRadius());
    if (trackbar)
        for (auto p : {SA::TRACKBAR_A, SA::TRACKBAR_C})
            push(v, x.getLocation(p));
    for (auto p : {SA::TIEROD_K, SA::DRAGLINK_C, SA::BELLCRANK_DRAGLINK, SA::BELLCRANK_TIEROD, SA::BELLCRANK_AXLE})
        push(v, x.getLocation(p));
    element_values(v, x);
    return v;
}

using LA = ChLeafspringAxle;
static Doc leaf_doc(const std::string& vehicle, const std::string& name, LA& x, bool port) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "LeafspringAxle");
    spindle_tube(d, x);
    elements(d, x, port);
    return d;
}

static std::vector<double> leaf_values(LA& x) {
    std::vector<double> v;
    spindle_tube_values(v, x);
    element_values(v, x);
    return v;
}

// The G500 axles: a linear spring with stops whose one curve m_bump acts in bump and in rebound (the port keys
// "Bump Stop Curve Data" and "Rebound Stop Curve Data"), and a degressive shock with a compression and an expansion
// coefficient (the port keys of DegressiveDamperForce). The C++ template description (port false) takes the
// linear spring with stops and the compression coefficient, which its reader accepts.
template <class SF, class DF, class A>
static void g500_elements(Doc& d, A& x, bool port) {
    auto* s = dynamic_cast<SF*>(x.getSpringForceFunctor().get());
    auto* k = dynamic_cast<DF*>(x.getShockForceFunctor().get());
    if (!s || !k)
        throw std::runtime_error("unexpected G500 functor");
    d.v3("Spring|Location Chassis", x.getLocation(A::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(A::SPRING_A));
    d.n("Spring|Free Length", x.getSpringRestLength());
    d.n("Spring|Spring Coefficient", s->m_spring_constant);
    d.n("Spring|Minimum Length", s->m_min_length);
    d.n("Spring|Maximum Length", s->m_max_length);
    if (port) {
        d.t("Spring|Bump Stop Curve Data", modeldoc::table(s->m_bump));
        d.t("Spring|Rebound Stop Curve Data", modeldoc::table(s->m_bump));
    }
    d.v3("Shock|Location Chassis", x.getLocation(A::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(A::SHOCK_A));
    if (port) {
        d.n("Shock|Damping Coefficient Compression", k->m_slope_compr);
        d.n("Shock|Damping Coefficient Expansion", k->m_slope_expand);
        d.n("Shock|Degressivity Compression", k->m_degres_compr);
        d.n("Shock|Degressivity Expansion", k->m_degres_expand);
    } else {
        d.n("Shock|Damping Coefficient", k->m_slope_compr);
    }
    d.n("Axle|Inertia", x.getAxleInertia());
}

template <class A>
static void panhard_common(Doc& d, A& x) {
    spindle_tube(d, x);
    link(d, "Panhard Rod", x.getPanhardRodMass(), x.getPanhardRodInertia(), x.getPanhardRodRadius());
    d.v3("Panhard Rod|Location Axle", x.getLocation(A::PANHARD_A));
    d.v3("Panhard Rod|Location Chassis", x.getLocation(A::PANHARD_C));
    link(d, "Anti Roll Bar", x.getARBMass(), x.getARBInertia(), x.getARBRadius());
    d.v3("Anti Roll Bar|Location Axle", x.getLocation(A::ANTIROLL_A));
    d.v3("Anti Roll Bar|Location Chassis", x.getLocation(A::ANTIROLL_C));
    d.n("Anti Roll Bar|Rotational Stiffness", x.getARBStiffness());
    d.n("Anti Roll Bar|Rotational Damping", x.getARBDamping());
}

template <class A>
static void panhard_common_values(std::vector<double>& v, A& x) {
    spindle_tube_values(v, x);
    v.push_back(x.getPanhardRodMass());
    push(v, x.getPanhardRodInertia());
    v.insert(v.end(), {x.getPanhardRodRadius(), x.getARBMass()});
    push(v, x.getARBInertia());
    v.insert(v.end(), {x.getARBRadius(), x.getARBStiffness(), x.getARBDamping()});
    for (auto p : {A::PANHARD_A, A::PANHARD_C, A::ANTIROLL_A, A::ANTIROLL_C})
        push(v, x.getLocation(p));
}

using RP = ChRigidPanhardAxle;
static Doc rear_panhard_doc(const std::string& vehicle, const std::string& name, gclass::G500_RearAxle& x, bool port) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "RigidPanhardAxle");
    panhard_common(d, x);
    g500_elements<gclass::GCLASS_SpringForceRear, gclass::GCLASS_ShockForceRear>(d, x, port);
    return d;
}

static std::vector<double> rear_panhard_values(RP& x) {
    std::vector<double> v;
    panhard_common_values(v, x);
    element_values(v, x);
    return v;
}

using TP = ChToeBarRigidPanhardAxle;
static Doc front_panhard_doc(const std::string& vehicle, const std::string& name, gclass::G500_FrontAxle& x, bool port) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "ToeBarRigidPanhardAxle");
    panhard_common(d, x);
    d.n("Knuckle|Mass", x.getKnuckleMass());
    d.v3("Knuckle|COM", x.getLocation(TP::KNUCKLE_CM));
    d.v3("Knuckle|Inertia", x.getKnuckleInertia());
    d.n("Knuckle|Radius", x.getKnuckleRadius());
    d.v3("Knuckle|Location Lower", x.getLocation(TP::KNUCKLE_L));
    d.v3("Knuckle|Location Upper", x.getLocation(TP::KNUCKLE_U));
    d.v3("Knuckle|Location Draglink", x.getLocation(TP::KNUCKLE_DRL));
    link(d, "Tierod", x.getTierodMass(), x.getTierodInertia(), x.getTierodRadius());
    d.v3("Tierod|Location Knuckle", x.getLocation(TP::TIEROD_K));
    link(d, "Draglink", x.getDraglinkMass(), x.getDraglinkInertia(), x.getDraglinkRadius());
    d.v3("Draglink|Location Chassis", x.getLocation(TP::DRAGLINK_C));
    g500_elements<gclass::GCLASS_SpringForceFront, gclass::GCLASS_ShockForceFront>(d, x, port);
    return d;
}

static std::vector<double> front_panhard_values(TP& x) {
    std::vector<double> v;
    panhard_common_values(v, x);
    v.push_back(x.getKnuckleMass());
    push(v, x.getLocation(TP::KNUCKLE_CM));
    push(v, x.getKnuckleInertia());
    v.push_back(x.getKnuckleRadius());
    for (auto p : {TP::KNUCKLE_L, TP::KNUCKLE_U, TP::KNUCKLE_DRL})
        push(v, x.getLocation(p));
    v.push_back(x.getTierodMass());
    push(v, x.getTierodInertia());
    v.push_back(x.getTierodRadius());
    push(v, x.getLocation(TP::TIEROD_K));
    v.push_back(x.getDraglinkMass());
    push(v, x.getDraglinkInertia());
    v.push_back(x.getDraglinkRadius());
    push(v, x.getLocation(TP::DRAGLINK_C));
    element_values(v, x);
    return v;
}

// CityBus_SolidAxleFront and CityBus_SolidAxleRear do not override the pure trackbar getters of ChSolidAxle
// (ChSolidAxle.h:188, 205 and 224), so neither can be constructed. This derived class supplies them, unused, to read
// the getters that the classes declare.
template <class B>
struct WithoutTrackbar : B {
    using B::B;
    double getTrackbarMass() const override { return 0; }
    double getTrackbarRadius() const override { return 0; }
    const ChVector3d& getTrackbarInertia() const override {
        static const ChVector3d zero(0, 0, 0);
        return zero;
    }
};

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::map<std::string, std::ofstream> tables;
    std::ofstream csv(dir + "/cars2.csv"), forces(dir + "/cars2-forces.csv"), trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    int variant = 0;
    ChLinkTSDA link;
    auto table = [&](const Doc& d) -> std::ofstream& {
        auto it = tables.find(d.vehicle);
        if (it == tables.end())
            it = tables.emplace(d.vehicle, std::ofstream(dir + "/" + d.vehicle + ".tsv")).first;
        return it->second;
    };
    auto row = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(table(d));
        csv << variant << ',' << kind;
        for (double x : cls)
            csv << ',' << x;
        csv << '\n';
        trip << variant << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
    };
    auto sample = [&](int element, std::shared_ptr<ChLinkTSDA::ForceFunctor> f, double rest) {
        auto put = [&](double length, double vel) {
            forces << variant << ',' << element << ',' << length << ',' << vel << ','
                   << f->evaluate(0, rest, length, vel, link) << '\n';
        };
        if (element == 0) {
            // From 0.2 m below to 0.2 m above the free length, which reaches both stops of every class and the
            // end of their stop curves (the G500 minimum length is 0.142 m below its free length); a length
            // under 0.01 m is left out.
            for (int i = -8; i <= 8; i++)
                if (rest + 0.025 * i > 0.01)
                    put(rest + 0.025 * i, 0);
        }
        else {
            // A damper force does not depend on the length; 0.4 m keeps the sample away from a zero length.
            for (int i = -8; i <= 8; i++)
                put(0.4, 0.25 * i);
            put(0.4, -15);
            put(0.4, 15);
        }
    };
    auto antiroll = [&](const std::string& vehicle, const std::string& name, ChAntirollBarRSD& a) {
        Doc d = antiroll_doc(vehicle, name, a, true);
        std::ofstream(file) << d.json();
        AntirollBarRSD j(file);
        row(0, d, antiroll_values(a), antiroll_values(j));
        variant++;
    };
    auto strut = [&](const std::string& vehicle, const std::string& name, M& x) {
        Doc d = strut_doc(vehicle, name, x, true);
        std::ofstream(file) << strut_doc(vehicle, name, x, false).json();
        MacPhersonStrut j(file);
        auto v = strut_values(x), w = strut_values(j);
        row(1, d, v, w);
        sample(0, x.getSpringForceFunctor(), x.getSpringRestLength());
        sample(1, x.getShockForceFunctor(), x.getShockRestLength());
        variant++;
    };
    auto single = [&](const std::string& vehicle, const std::string& name, S& x) {
        Doc d = single_doc(vehicle, name, x, true);
        std::ofstream(file) << d.json();
        SingleWishbone j(file);
        row(2, d, single_values(x), single_values(j));
        // The shock is one spring-damper: element 0 samples its spring at rest, element 1 its damping.
        sample(0, x.getShockForceFunctor(), x.getShockRestLength());
        sample(1, x.getShockForceFunctor(), x.getShockRestLength());
        variant++;
    };
    auto rigid = [&](const std::string& vehicle, const std::string& name, ChRigidSuspension& x) {
        Doc d = rigid_doc(vehicle, name, x, true);
        std::ofstream(file) << d.json();
        RigidSuspension j(file);
        row(3, d, rigid_values(x), rigid_values(j));
        variant++;
    };
    // The C++ templates take the description without the port keys of the dampers.
    auto axle = [&](int kind, Doc d, Doc cpp, auto& x, auto values, auto read) {
        std::ofstream(file) << cpp.json();
        auto j = read(file);
        row(kind, d, values(x), values(*j));
        sample(0, x.getSpringForceFunctor(), x.getSpringRestLength());
        sample(1, x.getShockForceFunctor(), x.getShockRestLength());
        variant++;
    };
    {
        bmw::BMW_E90_AntiRollBarFront f("front");
        bmw::BMW_E90_AntiRollBarRear r("rear");
        antiroll("bmw", "BMW_E90_AntiRollBarFront", f);
        antiroll("bmw", "BMW_E90_AntiRollBarRear", r);
        bmw::BMW_E90_MacPhersonStrut s("front");
        strut("bmw", "BMW_E90_MacPhersonStrut", s);
    }
    {
        gator::Gator_SingleWishbone w("front");
        single("gator", "Gator_SingleWishbone", w);
        gator::Gator_RigidSuspension r("rear");
        rigid("gator", "Gator_RigidSuspension", r);
        gator::Gator_SimpleDriveline line("driveline");
        Doc d;
        modeldoc::header(d, "gator", "Gator_SimpleDriveline", "Driveline", "SimpleDrivelineXWD");
        d.s("Template Name", line.GetTemplateName());
        d.n("Differential Max Bias", line.m_diff_bias);
        row(4, d, {double(line.GetNumDrivenAxles()), line.m_diff_bias}, {1, line.m_diff_bias});
        variant++;
        // Synchronize on two free shafts of the driven axle 1.
        std::ofstream drive(dir + "/cars2-driveline.csv");
        drive << std::setprecision(17);
        line.m_driven_axles = {1};
        line.m_left = chrono_types::make_shared<ChShaft>();
        line.m_right = chrono_types::make_shared<ChShaft>();
        const double cases[16][3] = {{0, 0, 100},     {10, 10, 100},  {10, 9.9, 100},   {10, 9.75, 100},
                                     {10, 9.7, 100},  {10, 9.6, 100}, {10, 9.5, 100},   {10, 9.4, 100},
                                     {9.4, 10, 100},  {-3, 2, 250},   {2, -3, -250},    {-5, -5.3, -80},
                                     {0, 0.3, 40},    {0.6, 0, 40},   {1e3, 999.7, 1e4}, {4, 4.35, 0}};
        int k = 0;
        auto step = [&](double l, double r, double torque) {
            line.m_left->SetPosDt(l);
            line.m_right->SetPosDt(r);
            line.Synchronize(0, DriverInputs(), torque);
            drive << k++ << ',' << l << ',' << r << ',' << torque << ',' << line.GetOutputDriveshaftSpeed() << ','
                  << line.GetSpindleTorque(1, LEFT) << ',' << line.GetSpindleTorque(1, RIGHT) << ','
                  << line.GetSpindleTorque(0, LEFT) << '\n';
        };
        for (auto& c : cases)
            step(c[0], c[1], c[2]);
        line.Disconnect();
        step(7, 6, 300);
        if (!drive)
            throw std::runtime_error("failed to write the driveline replay");
    }
    {
        jeep::Cherokee_EngineShafts e("engine");
        Doc d = modelpower::shafts_engine("jeep", "Cherokee_EngineShafts", e);
        std::ofstream(file) << d.json();
        EngineShafts je(file);
        row(5, d, modelpower::engine_values(e), modelpower::engine_values(je));
        variant++;
        jeep::Cherokee_AutomaticTransmissionShafts t("transmission");
        d = modelpower::shafts_transmission("jeep", "Cherokee_AutomaticTransmissionShafts", t);
        std::ofstream(file) << d.json();
        AutomaticTransmissionShafts jt(file);
        row(6, d, modelpower::transmission_values(t), modelpower::transmission_values(jt));
        variant++;
        jeep::Cherokee_SolidAxleFront f("front");
        axle(7, solid_doc("jeep", "Cherokee_SolidAxleFront", f, true), solid_doc("jeep", "", f, false), f,
             [](SA& x) { return solid_values(x); },
             [](const std::string& p) { return std::make_unique<SolidAxle>(p); });
        jeep::Cherokee_SolidAxleRear r("rear");
        axle(8, leaf_doc("jeep", "Cherokee_SolidAxleRear", r, true), leaf_doc("jeep", "", r, false), r, leaf_values,
             [](const std::string& p) { return std::make_unique<LeafspringAxle>(p); });
        for (int rear = 0; rear < 2; rear++) {
            std::unique_ptr<SA> c;
            if (rear)
                c = std::make_unique<WithoutTrackbar<citybus::CityBus_SolidAxleRear>>("rear");
            else
                c = std::make_unique<WithoutTrackbar<citybus::CityBus_SolidAxleFront>>("front");
            const auto v = solid_values(*c, false);
            row(11, solid_doc("citybus", rear ? "CityBus_SolidAxleRear" : "CityBus_SolidAxleFront", *c, true, false), v,
                v);
            sample(0, c->getSpringForceFunctor(), c->getSpringRestLength());
            sample(1, c->getShockForceFunctor(), c->getShockRestLength());
            variant++;
        }
        gclass::G500_FrontAxle gf("front");
        axle(10, front_panhard_doc("gclass", "G500_FrontAxle", gf, true), front_panhard_doc("gclass", "", gf, false), gf,
             front_panhard_values, [](const std::string& p) { return std::make_unique<ToeBarRigidPanhardAxle>(p); });
        gclass::G500_RearAxle gr("rear");
        axle(9, rear_panhard_doc("gclass", "G500_RearAxle", gr, true), rear_panhard_doc("gclass", "", gr, false), gr,
             rear_panhard_values, [](const std::string& p) { return std::make_unique<RigidPanhardAxle>(p); });
    }
    {
        // Cherokee_Vehicle after Initialize: the part classes of Cherokee_Vehicle::Create (the SIMPLE brake type
        // falls through to the shaft brakes), the axle and steering locations, the limits and the driven axles.
        jeep::Cherokee_Vehicle v(false, BrakeType::SHAFTS);
        v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
        // The class names written below are those of the compiled objects.
        bool classes = dynamic_cast<jeep::Cherokee_Chassis*>(v.GetChassis().get()) &&
                       dynamic_cast<jeep::Cherokee_SolidAxleFront*>(v.GetAxle(0)->m_suspension.get()) &&
                       dynamic_cast<jeep::Cherokee_SolidAxleRear*>(v.GetAxle(1)->m_suspension.get()) &&
                       dynamic_cast<jeep::Cherokee_Steering*>(v.GetSteering(0).get()) &&
                       dynamic_cast<jeep::Cherokee_Driveline4WD*>(v.GetDriveline().get());
        for (int i = 0; i < 2; i++)
            for (auto side : {LEFT, RIGHT})
                classes = classes && dynamic_cast<jeep::Cherokee_Wheel*>(v.GetAxle(i)->m_wheels[side].get()) &&
                          dynamic_cast<jeep::Cherokee_BrakeShafts*>(v.GetAxle(i)->GetBrake(side).get());
        if (!classes)
            throw std::runtime_error("unexpected Cherokee_Vehicle part class");
        // cars2-vehicle.csv: the numbers of the description, from the compiled vehicle.
        std::ofstream numbers(dir + "/cars2-vehicle.csv");
        numbers << std::setprecision(17);
        std::vector<double> n;
        for (int i = 0; i < 2; i++)
            push(n, v.GetAxle(i)->m_suspension->GetRelPosition());
        push(n, v.GetSteering(0)->GetRelTransform().GetPos());
        const ChQuaternion<> r = v.GetSteering(0)->GetRelTransform().GetRot();
        n.insert(n.end(), {r.e0(), r.e1(), r.e2(), r.e3(), v.GetWheelbase(), v.GetMinTurningRadius(),
                           v.GetMaxSteeringAngle(), double(v.GetNumberAxles())});
        const auto& axles = v.GetDriveline()->GetDrivenAxleIndexes();
        n.push_back(double(axles.size()));
        n.insert(n.end(), axles.begin(), axles.end());
        for (size_t i = 0; i < n.size(); i++)
            numbers << (i ? "," : "") << n[i];
        numbers << '\n';
        if (!numbers)
            throw std::runtime_error("failed to write cars2-vehicle.csv");
        Doc d;
        modeldoc::header(d, "jeep", "Cherokee_Vehicle", "Vehicle", "WheeledVehicle");
        d.s("Chassis|Input File", "Cherokee_Chassis");
        const char* susp[2] = {"Cherokee_SolidAxleFront", "Cherokee_SolidAxleRear"};
        for (int i = 0; i < 2; i++) {
            const std::string k = "Axles[" + std::to_string(i) + "]|";
            const auto& a = *v.GetAxle(i);
            if (a.m_wheels.size() != 2 || a.m_antirollbar)
                throw std::runtime_error("unexpected Cherokee axle");
            d.s(k + "Suspension Input File", susp[i]);
            d.v3(k + "Suspension Location", a.m_suspension->GetRelPosition());
            if (i == 0)
                d.n(k + "Steering Index", 0);
            d.s(k + "Left Wheel Input File", "Cherokee_Wheel");
            d.s(k + "Right Wheel Input File", "Cherokee_Wheel");
            d.s(k + "Left Brake Input File", "Cherokee_BrakeShafts");
            d.s(k + "Right Brake Input File", "Cherokee_BrakeShafts");
        }
        d.s("Steering Subsystems[0]|Input File", "Cherokee_Steering");
        d.v3("Steering Subsystems[0]|Location", v.GetSteering(0)->GetRelTransform().GetPos());
        const ChQuaternion<> q = v.GetSteering(0)->GetRelTransform().GetRot();
        d.v("Steering Subsystems[0]|Orientation", {q.e0(), q.e1(), q.e2(), q.e3()});
        d.n("Wheelbase", v.GetWheelbase());
        d.n("Minimum Turning Radius", v.GetMinTurningRadius());
        d.n("Maximum Steering Angle (deg)", v.GetMaxSteeringAngle() * CH_RAD_TO_DEG);
        d.s("Driveline|Input File", "Cherokee_Driveline4WD");
        const auto& driven = v.GetDriveline()->GetDrivenAxleIndexes();
        d.v("Driveline|Suspension Indexes", std::vector<double>(driven.begin(), driven.end()));
        d.tsv(table(d));
    }
    std::remove(file.c_str());
    for (auto& t : tables)
        if (!t.second)
            throw std::runtime_error("failed to write " + t.first);
    if (!csv || !forces || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/bmw/BMW_E90_AntiRollBarFront.cpp" \
    "$models/bmw/BMW_E90_AntiRollBarRear.cpp" "$models/bmw/BMW_E90_MacPhersonStrut.cpp" \
    "$models/gator/Gator_SingleWishbone.cpp" "$models/gator/Gator_RigidSuspension.cpp" \
    "$models/gator/Gator_SimpleDriveline.cpp" "$models"/jeep/*.cpp "$models/citybus/CityBus_SolidAxle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
