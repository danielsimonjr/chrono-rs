#!/usr/bin/env bash
# Usage: bash models-leafsprings.sh BUILD OUT
# Reads the tube axle classes of chrono_models/vehicle: CityBus_LeafspringAxle,
# then Kraz_tractor_FrontSuspension (ToeBarLeafspringAxle),
# Kraz_tractor_RearSuspension and Kraz_trailer_Suspension (LeafspringAxle),
# FMTV_ToebarLeafspringAxle, LMTV_LeafspringAxle, MTV_LeafspringAxle1 and 2,
# Duro_DeDionAxle and Duro_ToeBarDeDionAxle, U401_PushPipeAxle and
# U401_ToeBarPushPipeAxle, and MTV_Solid3LinkAxle1 and 2 (SolidThreeLinkAxle),
# in this order (the variants from 0), then UAZBUS_LeafspringAxle,
# CityBus_ToeBarLeafspringAxle and UAZBUS_ToeBarLeafspringAxle (variants 14
# to 16), UAZBUS_SAELeafspringAxle and UAZBUS_SAEToeBarLeafspringAxle
# (variants 17 and 18), and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the LeafspringAxle,
#    ToeBarLeafspringAxle, DeDionAxle, ToeBarDeDionAxle, PushPipeAxle,
#    ToeBarPushPipeAxle and SolidThreeLinkAxle templates (see models-doc.h for
#    the columns). This is rust/src/vehicle_models/leafsprings.tsv. Each
#    spring functor of these classes is a linear spring with bump and rebound
#    stops and one stop curve, written as a linear spring with its stop
#    lengths and its stop curve in the port keys "Bump Stop Curve Data" and
#    "Rebound Stop Curve Data" of rust/src/tsda.rs. The curve ends at 12500 N
#    for 0.05 m; the C++ JSON templates ignore these keys and apply the
#    default curve, which rises to 125000 N at 0.06 m. Each shock functor is
#    the formula of DegressiveDamperForce and is written with the degressive
#    damper keys. The drag link point of a toe-bar knuckle takes a negative Y
#    when the class actuates the right knuckle (Duro_ToeBarDeDionAxle), as the
#    C++ templates read it. The De Dion "Location Stabilizer", where the
#    classes draw their stabilizer connectors, is read by neither template.
#  - leafsprings.csv: the values of each class, from its getters, one row per
#    variant: variant, then 33 values: spindle mass [kg], COM xyz [m], inertia
#    xyz [kg.m2], radius and width [m]; axle tube mass, COM, inertia, radius;
#    spring chassis and axle points, shock chassis and axle points; axle
#    inertia [kg.m2], camber and toe angles [rad], spring free length [m].
#  - leafsprings-steering.csv: one row per toe-bar class: variant, knuckle
#    mass, COM, inertia and radius, lower and upper knuckle points, knuckle
#    drag link point (signed as above), tie rod knuckle point, tie rod mass,
#    inertia and radius, drag link chassis point, drag link mass, inertia and
#    radius (33 values).
#  - leafsprings-guides.csv: one row per guided class: variant, kind, then 24
#    values, zero padded: kind 0 push pipe: portal offset [m], push pipe
#    chassis point, Panhard rod mass, inertia and radius, rod chassis and
#    axle points; kind 1 De Dion: tube chassis connector, Watt center and side
#    link masses, link radius, center and side link inertias, the left and
#    right link to center points and link to chassis points; kind 2 three-link:
#    triangle mass, inertia, chassis and axle points, longitudinal link mass,
#    inertia, chassis and axle points.
#  - leafsprings-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension. Columns: variant, element (0 spring, 1 shock),
#    length [m], velocity [m/s], force of the class functor, force of the
#    functor that the C++ JSON template builds from the description. For each
#    variant the spring is sampled at rest every 0.01 m from 0.1 m below to
#    0.1 m above each stop length and at each stop length and the next double
#    on each side, the shock at 13 speeds from -3 to 3 m/s and at -15, -0.001,
#    0.001 and 15 m/s.
#  - leafsprings-sae.csv: the leaves of the SAE class, one row: variant, then
#    31 values: front hanger, rear hanger, clamp A, clamp B and shackle points
#    xyz [m]; mass [kg] and inertia xyz [kg.m2] of the front leaf, the rear
#    leaf, the half clamp and the shackle. The SAE class has its spring under
#    "Auxiliary Spring" in models.tsv, and its leaf stiffness, bias and preload
#    read back from its four rotational spring functors.
#  - leafsprings-sae-torques.csv: torques [N.m] of the rotational spring
#    functors of the SAE class. Columns: variant, spring (0 lateral A, 1
#    lateral B, 2 vertical A, 3 vertical B), angle [rad] (-0.05, 0, 0.013,
#    0.05), rate [rad/s] (-0.31, 0, 0.31), torque of the class functor, torque
#    of the functor that the C++ JSON template builds.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the values of the class (the three CSVs above)
#    and of the C++ JSON template.
# UAZBUS_SAEToeBarLeafspringAxle damps its rotational springs at 0.05 times
# their stiffness, where both SAE templates apply 0.01: the port keys
# "Rotational Damping Factor" and "Rear Lateral Damping Factor" hold the
# factors. The class damps the rear lateral spring with the stiffness of the
# front one (UAZBUS_SAEToeBarLeafspringAxle.cpp:219): models.tsv gives 0.05 as
# the documented value of the second key and the factor of the functor as the
# compiled one.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-leafsprings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <type_traits>
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/DeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/LeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/PushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarPushPipeAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SAELeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SAEToeBarLeafspringAxle.h"
// The spring and shock functors are declared in the source files only.
#include "chrono_models/vehicle/citybus/CityBus_LeafspringAxle.cpp"
#include "chrono_models/vehicle/duro/Duro_DeDionAxle.cpp"
#include "chrono_models/vehicle/duro/Duro_ToeBarDeDionAxle.cpp"
#include "chrono_models/vehicle/kraz/Kraz_tractor_FrontSuspension.cpp"
#include "chrono_models/vehicle/kraz/Kraz_tractor_RearSuspension.cpp"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Suspension.cpp"
#include "chrono_models/vehicle/mtv/FMTV_ToebarLeafspringAxle.cpp"
#include "chrono_models/vehicle/mtv/LMTV_LeafspringAxle.cpp"
#include "chrono_models/vehicle/mtv/MTV_LeafspringAxle1.cpp"
#include "chrono_models/vehicle/mtv/MTV_LeafspringAxle2.cpp"
#include "chrono_models/vehicle/mtv/MTV_Solid3LinkAxle1.cpp"
#include "chrono_models/vehicle/mtv/MTV_Solid3LinkAxle2.cpp"
#include "chrono_models/vehicle/mtv/MTV_SpringDamper.cpp"
#include "chrono_models/vehicle/unimog/U401_PushPipeAxle.cpp"
#include "chrono_models/vehicle/unimog/U401_ToeBarPushPipeAxle.cpp"
#include "chrono_models/vehicle/citybus/CityBus_ToeBarLeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_LeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_ToeBarLeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_SAELeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_SAEToeBarLeafspringAxle.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

// The seven tube axle templates share the names of their getters and hardpoints.
template <class A>
constexpr bool steered = std::is_base_of_v<ChToeBarLeafspringAxle, A> || std::is_base_of_v<ChToeBarPushPipeAxle, A> ||
                         std::is_base_of_v<ChToeBarDeDionAxle, A> || std::is_base_of_v<ChSAEToeBarLeafspringAxle, A>;
template <class A>
constexpr bool push_pipe = std::is_base_of_v<ChPushPipeAxle, A> || std::is_base_of_v<ChToeBarPushPipeAxle, A>;
template <class A>
constexpr bool de_dion = std::is_base_of_v<ChDeDionAxle, A> || std::is_base_of_v<ChToeBarDeDionAxle, A>;

template <class A>
constexpr bool three_link = std::is_base_of_v<ChSolidThreeLinkAxle, A>;

template <class A>
static std::string template_name() {
    std::string t = push_pipe<A>    ? "PushPipeAxle"
                    : de_dion<A>    ? "DeDionAxle"
                    : three_link<A> ? "SolidThreeLinkAxle"
                                    : "LeafspringAxle";
    return steered<A> ? "ToeBar" + t : t;
}

// Knuckle to draglink point, with the sign of Y that selects the actuated knuckle in the C++ JSON template
// (negative: the right knuckle).
template <class A>
static ChVector3d draglink_knuckle(A& x) {
    ChVector3d p = x.getLocation(A::KNUCKLE_DRL);
    p.y() = x.isLeftKnuckleActuated() ? std::abs(p.y()) : -std::abs(p.y());
    return p;
}

// S and C are the spring and shock functor classes of the model: a linear spring with one stop curve applied in
// bump and in rebound past its stop lengths, and the formula of DegressiveDamperForce.
template <class S, class C, class A>
static Doc tube_doc(const std::string& vehicle, const std::string& name, A& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", template_name<A>());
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
    if constexpr (push_pipe<A>) {
        d.n("Axle Tube|Portal Offset", x.getPortalOffset());
        d.v3("Axle Tube|Location Connector Chassis", x.getLocation(A::AXLE_C));
        d.n("Panhard Rod|Mass", x.getPanhardRodMass());
        d.v3("Panhard Rod|Inertia", x.getPanhardRodInertia());
        d.n("Panhard Rod|Radius", x.getPanhardRodRadius());
        d.v3("Panhard Rod|Location Connector Chassis", x.getLocation(A::PANHARD_C));
        d.v3("Panhard Rod|Location Connector Axle", x.getLocation(A::PANHARD_A));
    }
    if constexpr (de_dion<A>) {
        d.v3("Axle Tube|Location Connector Chassis", x.getLocation(A::AXLE_C));
        // Read by neither template reader; the class draws its stabilizer connectors there.
        d.v3("Axle Tube|Location Stabilizer", x.getLocation(A::STABI_CON));
        d.n("Watt Mechanism|Center Link Mass", x.getWattCenterMass());
        d.n("Watt Mechanism|Side Link Mass", x.getWattSideMass());
        d.n("Watt Mechanism|Link Radius", x.getWattLinkRadius());
        d.v3("Watt Mechanism|Center Link Inertia", x.getWattCenterInertia());
        d.v3("Watt Mechanism|Side Link Inertia", x.getWattSideInertia());
        d.v3("Watt Mechanism|Location Left Link to Center", x.getLocation(A::WATT_CNT_LE));
        d.v3("Watt Mechanism|Location Right Link to Center", x.getLocation(A::WATT_CNT_RI));
        d.v3("Watt Mechanism|Location Left Link to Chassis", x.getLocation(A::WATT_LE_CH));
        d.v3("Watt Mechanism|Location Right Link to Chassis", x.getLocation(A::WATT_RI_CH));
    }
    if constexpr (three_link<A>) {
        d.n("Triangular Link|Mass", x.getTriangleMass());
        d.v3("Triangular Link|Inertia", x.getTriangleInertia());
        d.v3("Triangular Link|Location Chassis", x.getLocation(A::TRIANGLE_C));
        d.v3("Triangular Link|Location Axle", x.getLocation(A::TRIANGLE_A));
        d.n("Longitudinal Link|Mass", x.getLinkMass());
        d.v3("Longitudinal Link|Inertia", x.getLinkInertia());
        d.v3("Longitudinal Link|Location Chassis", x.getLocation(A::LINK_C));
        d.v3("Longitudinal Link|Location Axle", x.getLocation(A::LINK_A));
    }
    if constexpr (steered<A>) {
        d.n("Knuckle|Mass", x.getKnuckleMass());
        d.v3("Knuckle|COM", x.getLocation(A::KNUCKLE_CM));
        d.v3("Knuckle|Inertia", x.getKnuckleInertia());
        d.n("Knuckle|Radius", x.getKnuckleRadius());
        d.v3("Knuckle|Location Lower", x.getLocation(A::KNUCKLE_L));
        d.v3("Knuckle|Location Upper", x.getLocation(A::KNUCKLE_U));
        d.v3("Knuckle|Location Draglink", draglink_knuckle(x));
        d.n("Tierod|Mass", x.getTierodMass());
        d.v3("Tierod|Inertia", x.getTierodInertia());
        d.v3("Tierod|Location Knuckle", x.getLocation(A::TIEROD_K));
        d.n("Tierod|Radius", x.getTierodRadius());
        d.n("Draglink|Mass", x.getDraglinkMass());
        d.v3("Draglink|Inertia", x.getDraglinkInertia());
        d.v3("Draglink|Location Chassis", x.getLocation(A::DRAGLINK_C));
        d.n("Draglink|Radius", x.getDraglinkRadius());
    }
    d.v3("Spring|Location Chassis", x.getLocation(A::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(A::SPRING_A));
    auto* s = dynamic_cast<S*>(x.getSpringForceFunctor().get());
    if (!s)
        throw std::runtime_error("unexpected spring functor");
    d.n("Spring|Free Length", x.getSpringRestLength());
    d.n("Spring|Spring Coefficient", s->m_spring_constant);
    d.n("Spring|Minimum Length", s->m_min_length);
    d.n("Spring|Maximum Length", s->m_max_length);
    // The class applies its one curve in bump and in rebound.
    d.t("Spring|Bump Stop Curve Data", modeldoc::table(s->m_bump));
    d.t("Spring|Rebound Stop Curve Data", modeldoc::table(s->m_bump));
    d.v3("Shock|Location Chassis", x.getLocation(A::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(A::SHOCK_A));
    auto* c = dynamic_cast<C*>(x.getShockForceFunctor().get());
    if (!c || c->m_slope_compr != c->m_slope_expand)
        throw std::runtime_error("unexpected shock functor");
    d.n("Shock|Damping Coefficient", c->m_slope_expand);
    d.n("Shock|Degressivity Compression", c->m_degres_compr);
    d.n("Shock|Degressivity Expansion", c->m_degres_expand);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

// The 33 values of leafsprings.csv.
template <class A>
static std::vector<double> values(A& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(A::SPINDLE));
    push(v, x.getSpindleInertia());
    v.push_back(x.getSpindleRadius());
    v.push_back(x.getSpindleWidth());
    v.push_back(x.getAxleTubeMass());
    push(v, x.getAxleTubeCOM());
    push(v, x.getAxleTubeInertia());
    v.push_back(x.getAxleTubeRadius());
    for (auto p : {A::SPRING_C, A::SPRING_A, A::SHOCK_C, A::SHOCK_A})
        push(v, x.getLocation(p));
    for (double y : {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength()})
        v.push_back(y);
    return v;
}

// The 33 values of leafsprings-steering.csv.
template <class A>
static std::vector<double> steering_values(A& x) {
    std::vector<double> v{x.getKnuckleMass()};
    push(v, x.getLocation(A::KNUCKLE_CM));
    push(v, x.getKnuckleInertia());
    v.push_back(x.getKnuckleRadius());
    push(v, x.getLocation(A::KNUCKLE_L));
    push(v, x.getLocation(A::KNUCKLE_U));
    push(v, draglink_knuckle(x));
    push(v, x.getLocation(A::TIEROD_K));
    v.push_back(x.getTierodMass());
    push(v, x.getTierodInertia());
    v.push_back(x.getTierodRadius());
    push(v, x.getLocation(A::DRAGLINK_C));
    v.push_back(x.getDraglinkMass());
    push(v, x.getDraglinkInertia());
    v.push_back(x.getDraglinkRadius());
    return v;
}

// The values of leafsprings-guides.csv, padded to 24.
template <class A>
static std::vector<double> guide_values(A& x) {
    std::vector<double> v;
    if constexpr (push_pipe<A>) {
        v.push_back(x.getPortalOffset());
        push(v, x.getLocation(A::AXLE_C));
        v.push_back(x.getPanhardRodMass());
        push(v, x.getPanhardRodInertia());
        v.push_back(x.getPanhardRodRadius());
        push(v, x.getLocation(A::PANHARD_C));
        push(v, x.getLocation(A::PANHARD_A));
    }
    if constexpr (de_dion<A>) {
        push(v, x.getLocation(A::AXLE_C));
        v.push_back(x.getWattCenterMass());
        v.push_back(x.getWattSideMass());
        v.push_back(x.getWattLinkRadius());
        push(v, x.getWattCenterInertia());
        push(v, x.getWattSideInertia());
        for (auto p : {A::WATT_CNT_LE, A::WATT_CNT_RI, A::WATT_LE_CH, A::WATT_RI_CH})
            push(v, x.getLocation(p));
    }
    if constexpr (three_link<A>) {
        v.push_back(x.getTriangleMass());
        push(v, x.getTriangleInertia());
        push(v, x.getLocation(A::TRIANGLE_C));
        push(v, x.getLocation(A::TRIANGLE_A));
        v.push_back(x.getLinkMass());
        push(v, x.getLinkInertia());
        push(v, x.getLocation(A::LINK_C));
        push(v, x.getLocation(A::LINK_A));
    }
    v.resize(24, 0.0);
    return v;
}

// The keys and values of the SAE leaf spring class.
namespace sae {

// Spring and shock keys of a class whose functors are the copies of
// CityBus_SpringForceRear and CityBus_ShockForceRear.
template <class Spring, class X>
static void spring_keys(Doc& d, X& x, const std::string& g) {
    auto* s = dynamic_cast<Spring*>(x.getSpringForceFunctor().get());
    if (!s)
        throw std::runtime_error("unexpected spring functor");
    d.n(g + "|Free Length", x.getSpringRestLength());
    d.n(g + "|Spring Coefficient", s->m_spring_constant);
    d.n(g + "|Minimum Length", s->m_min_length);
    d.n(g + "|Maximum Length", s->m_max_length);
    // The class applies its one curve in bump and in rebound.
    d.t(g + "|Bump Stop Curve Data", modeldoc::table(s->m_bump));
    d.t(g + "|Rebound Stop Curve Data", modeldoc::table(s->m_bump));
}

template <class Shock, class X>
static void shock_keys(Doc& d, X& x) {
    auto* c = dynamic_cast<Shock*>(x.getShockForceFunctor().get());
    if (!c || c->m_slope_compr != c->m_slope_expand)
        throw std::runtime_error("unexpected shock functor");
    d.n("Shock|Damping Coefficient", c->m_slope_expand);
    d.n("Shock|Degressivity Compression", c->m_degres_compr);
    d.n("Shock|Degressivity Expansion", c->m_degres_expand);
}

// The spring and shock functor types of a class.
template <class S, class C>
struct Laws {
    using Spring = S;
    using Shock = C;
};

// Keys common to both templates, in the order of the LeafspringAxle file.
template <class Spring, class Shock, class X>
static Doc leaf_doc(const std::string& vehicle, const std::string& name, const std::string& templ, X& x,
                    const std::string& spring = "Spring") {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", templ);
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(X::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle Tube|Mass", x.getAxleTubeMass());
    d.v3("Axle Tube|COM", x.getAxleTubeCOM());
    d.v3("Axle Tube|Inertia", x.getAxleTubeInertia());
    d.n("Axle Tube|Radius", x.getAxleTubeRadius());
    if constexpr (steered<X>) {
        d.n("Knuckle|Mass", x.getKnuckleMass());
        d.v3("Knuckle|COM", x.getLocation(X::KNUCKLE_CM));
        d.v3("Knuckle|Inertia", x.getKnuckleInertia());
        d.n("Knuckle|Radius", x.getKnuckleRadius());
        d.v3("Knuckle|Location Lower", x.getLocation(X::KNUCKLE_L));
        d.v3("Knuckle|Location Upper", x.getLocation(X::KNUCKLE_U));
        d.v3("Knuckle|Location Draglink", x.getLocation(X::KNUCKLE_DRL));
        d.n("Tierod|Mass", x.getTierodMass());
        d.v3("Tierod|Inertia", x.getTierodInertia());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Location Knuckle", x.getLocation(X::TIEROD_K));
        d.n("Draglink|Mass", x.getDraglinkMass());
        d.v3("Draglink|Inertia", x.getDraglinkInertia());
        d.n("Draglink|Radius", x.getDraglinkRadius());
        d.v3("Draglink|Location Chassis", x.getLocation(X::DRAGLINK_C));
    }
    d.v3(spring + "|Location Chassis", x.getLocation(X::SPRING_C));
    d.v3(spring + "|Location Axle", x.getLocation(X::SPRING_A));
    spring_keys<Spring>(d, x, spring);
    d.v3("Shock|Location Chassis", x.getLocation(X::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(X::SHOCK_A));
    shock_keys<Shock>(d, x);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

using Torque = utils::LinearSpringDamperTorque;

static Torque* torque(const std::shared_ptr<ChLinkRSDA::TorqueFunctor>& f) {
    auto* t = dynamic_cast<Torque*>(f.get());
    if (!t)
        throw std::runtime_error("unexpected torque functor");
    return t;
}

// The leaf keys of the SAELeafspringAxle template. The class builds its four
// rotational springs from the stiffness of each half times the square of its
// arm (clamp A to front hanger, clamp B to shackle), with a damping factor,
// 0.01 in the template; the keys are read back from the
// functors, and a class that the template cannot express stops the generator.
template <class X>
static void sae_keys(Doc& d, X& x) {
    auto *va = torque(x.getVertTorqueFunctorA()), *vb = torque(x.getVertTorqueFunctorB());
    auto *la = torque(x.getLatTorqueFunctorA()), *lb = torque(x.getLatTorqueFunctorB());
    const ChVector3d ra = x.getLocation(X::CLAMP_A) - x.getLocation(X::FRONT_HANGER);
    const ChVector3d rb = x.getLocation(X::CLAMP_B) - x.getLocation(X::SHACKLE);
    const double a2 = std::pow(ra.Length(), 2.0), b2 = std::pow(rb.Length(), 2.0);
    const double kva = va->m_k / a2, kvb = vb->m_k / b2, kla = la->m_k / a2, klb = lb->m_k / b2;
    const double bias = kvb / kva, preload = 2 * va->m_P * va->m_k / ra.x();
    auto near = [](double a, double b) { return std::abs(a - b) <= 1e-12 * std::max(std::abs(a), std::abs(b)); };
    bool damped = true;
    const double factor = std::round(va->m_c / va->m_k * 1e6) / 1e6;
    for (auto* t : {va, vb, la})
        damped = damped && near(t->m_c, factor * t->m_k);
    if (!damped || !near(klb, bias * kla) || la->m_P != 0 || lb->m_P != 0 ||
        !near(vb->m_P, preload / 2 * rb.x() / vb->m_k))
        throw std::runtime_error("rotational springs that the SAE template cannot express");
    d.v3("Leafspring|Location Front Hanger", x.getLocation(X::FRONT_HANGER));
    d.v3("Leafspring|Location Rear Hanger", x.getLocation(X::REAR_HANGER));
    d.v3("Leafspring|Location Clamp A", x.getLocation(X::CLAMP_A));
    d.v3("Leafspring|Location Clamp B", x.getLocation(X::CLAMP_B));
    d.v3("Leafspring|Location Shackle", x.getLocation(X::SHACKLE));
    d.n("Leafspring|Vertical Stiffness", kva + kvb);
    d.n("Leafspring|Stiffness Bias", bias);
    d.n("Leafspring|Lateral Stiffness", kla + klb);
    d.n("Leafspring|Vertical Preload Force", preload);
    if (factor != 0.01) {
        d.n("Leafspring|Rotational Damping Factor", factor);
        d.n("Leafspring|Rear Lateral Damping Factor", factor);
        d.compiled("Leafspring|Rear Lateral Damping Factor", 'n', {lb->m_c / lb->m_k});
    } else if (!near(lb->m_c, factor * lb->m_k)) {
        throw std::runtime_error("unexpected rear lateral damping");
    }
    d.n("Leafspring|Frontleaf|Mass", x.getFrontLeafMass());
    d.v3("Leafspring|Frontleaf|Inertia", x.getFrontLeafInertia());
    d.n("Leafspring|Rearleaf|Mass", x.getRearLeafMass());
    d.v3("Leafspring|Rearleaf|Inertia", x.getRearLeafInertia());
    d.n("Leafspring|Half Clamp|Mass", x.getClampMass());
    d.v3("Leafspring|Half Clamp|Inertia", x.getClampInertia());
    d.n("Leafspring|Shackle|Mass", x.getShackleMass());
    d.v3("Leafspring|Shackle|Inertia", x.getShackleInertia());
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

template <class X>
static std::vector<double> values(X& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(X::SPINDLE));
    push(v, x.getSpindleInertia());
    v.push_back(x.getSpindleRadius());
    v.push_back(x.getSpindleWidth());
    v.push_back(x.getAxleTubeMass());
    push(v, x.getAxleTubeCOM());
    push(v, x.getAxleTubeInertia());
    v.push_back(x.getAxleTubeRadius());
    for (auto p : {X::SPRING_C, X::SPRING_A, X::SHOCK_C, X::SHOCK_A})
        push(v, x.getLocation(p));
    for (double y : {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength()})
        v.push_back(y);
    return v;
}


// Points, masses and inertias of the leaves of an SAE class.
template <class X>
static std::vector<double> sae_values(X& x) {
    std::vector<double> v;
    for (auto p : {X::FRONT_HANGER, X::REAR_HANGER, X::CLAMP_A, X::CLAMP_B, X::SHACKLE})
        push(v, x.getLocation(p));
    v.push_back(x.getFrontLeafMass());
    push(v, x.getFrontLeafInertia());
    v.push_back(x.getRearLeafMass());
    push(v, x.getRearLeafInertia());
    v.push_back(x.getClampMass());
    push(v, x.getClampInertia());
    v.push_back(x.getShackleMass());
    push(v, x.getShackleInertia());
    return v;
}

}  // namespace sae

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

template <class T>
struct Tag {
    using type = T;
};

// The C++ JSON template of a model class.
template <class A>
struct Json;
template <>
struct Json<ChLeafspringAxle> {
    using type = LeafspringAxle;
};
template <>
struct Json<ChToeBarLeafspringAxle> {
    using type = ToeBarLeafspringAxle;
};
template <>
struct Json<ChPushPipeAxle> {
    using type = PushPipeAxle;
};
template <>
struct Json<ChToeBarPushPipeAxle> {
    using type = ToeBarPushPipeAxle;
};
template <>
struct Json<ChSolidThreeLinkAxle> {
    using type = SolidThreeLinkAxle;
};
template <>
struct Json<ChDeDionAxle> {
    using type = DeDionAxle;
};
template <>
struct Json<ChToeBarDeDionAxle> {
    using type = ToeBarDeDionAxle;
};

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/leafsprings.csv"),
        forces(dir + "/leafsprings-forces.csv"), steering(dir + "/leafsprings-steering.csv"),
        guides(dir + "/leafsprings-guides.csv"), sae(dir + "/leafsprings-sae.csv"),
        torques(dir + "/leafsprings-sae-torques.csv"), trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &steering, &guides, &sae, &torques, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    int variant = 0;
    // B is the Chrono template of the class X, S and C its spring and shock functors.
    auto axle = [&](auto base, auto spring, auto shock, auto& x, const std::string& vehicle, const std::string& name) {
        using B = typename decltype(base)::type;
        using S = typename decltype(spring)::type;
        using X = std::remove_reference_t<decltype(x)>;
        Doc d = tube_doc<S, typename decltype(shock)::type, B>(vehicle, name, x);
        d.tsv(table);
        std::ofstream(file) << d.json();
        typename Json<B>::type j(file);
        auto row = [&](std::ostream& out, const std::vector<double>& v) {
            out << variant;
            for (double y : v)
                out << ',' << y;
            out << '\n';
        };
        auto v = values<B>(x);
        if (v.size() != 33)
            throw std::runtime_error("unexpected column count");
        row(csv, v);
        double worst = difference(v, values<B>(j));
        if constexpr (steered<B>) {
            row(steering, steering_values<B>(x));
            worst = std::max(worst, difference(steering_values<B>(x), steering_values<B>(j)));
        }
        if constexpr (push_pipe<B> || de_dion<B> || three_link<B>) {
            guides << variant << ',' << (push_pipe<B> ? 0 : de_dion<B> ? 1 : 2);
            for (double y : guide_values<B>(x))
                guides << ',' << y;
            guides << '\n';
            worst = std::max(worst, difference(guide_values<B>(x), guide_values<B>(j)));
        }
        trip << variant << ',' << vehicle << ',' << name << ',' << worst << '\n';
        auto sample = [&](int element, double rest, double length, double vel) {
            auto a = element ? x.getShockForceFunctor() : x.getSpringForceFunctor();
            auto b = element ? j.getShockForceFunctor() : j.getSpringForceFunctor();
            forces << variant << ',' << element << ',' << length << ',' << vel << ','
                   << a->evaluate(0, rest, length, vel, link) << ',' << b->evaluate(0, rest, length, vel, link) << '\n';
        };
        auto* s = dynamic_cast<S*>(x.getSpringForceFunctor().get());
        for (double stop : {s->m_min_length, s->m_max_length})
            for (int i = -10; i <= 10; i++)
                sample(0, x.getSpringRestLength(), stop + 0.01 * i, 0);
        for (double stop : {s->m_min_length, s->m_max_length})
            for (double length : {std::nextafter(stop, 0.0), stop, std::nextafter(stop, 1e9)})
                sample(0, x.getSpringRestLength(), length, 0);
        for (int i = -6; i <= 6; i++)
            sample(1, x.getShockRestLength(), 0.5, 0.5 * i);
        for (double vel : {-1e-3, 1e-3, -15.0, 15.0})
            sample(1, x.getShockRestLength(), 0.5, vel);
        variant++;
        static_assert(std::is_base_of_v<B, X>);
    };
    citybus::CityBus_LeafspringAxle cb("rear");
    axle(Tag<ChLeafspringAxle>{}, Tag<citybus::CityBus_SpringForceRear>{}, Tag<citybus::CityBus_ShockForceRear>{},
         cb, "citybus", "CityBus_LeafspringAxle");
    // Duro, Kraz, MTV and Unimog U401, after the class above.
    kraz::Kraz_tractor_FrontSuspension kf("front");
    kraz::Kraz_tractor_RearSuspension kr("rear");
    kraz::Kraz_trailer_Suspension kt("trailer");
    fmtv::FMTV_ToebarLeafspringAxle ff("front");
    fmtv::LMTV_LeafspringAxle lr("rear");
    fmtv::MTV_LeafspringAxle1 m1("rear1");
    fmtv::MTV_LeafspringAxle2 m2("rear2");
    duro::Duro_DeDionAxle dr("rear");
    duro::Duro_ToeBarDeDionAxle df("front");
    unimog::U401_PushPipeAxle ur("rear");
    unimog::U401_ToeBarPushPipeAxle uf("front");
    axle(Tag<ChToeBarLeafspringAxle>{}, Tag<kraz::Tractor_SpringForceFront>{}, Tag<kraz::Tractor_ShockForceFront>{},
         kf, "kraz", "Kraz_tractor_FrontSuspension");
    axle(Tag<ChLeafspringAxle>{}, Tag<kraz::Tractor_SpringForceRear>{}, Tag<kraz::Tractor_ShockForceRear>{}, kr,
         "kraz", "Kraz_tractor_RearSuspension");
    axle(Tag<ChLeafspringAxle>{}, Tag<kraz::Trailer_SpringForceRear>{}, Tag<kraz::Trailer_ShockForceRear>{}, kt,
         "kraz", "Kraz_trailer_Suspension");
    axle(Tag<ChToeBarLeafspringAxle>{}, Tag<fmtv::FMTV_SpringForceFront>{}, Tag<fmtv::FMTV_ShockForceFront>{}, ff,
         "mtv", "FMTV_ToebarLeafspringAxle");
    axle(Tag<ChLeafspringAxle>{}, Tag<fmtv::LMTV_SpringForceRear>{}, Tag<fmtv::LMTV_ShockForceRear>{}, lr, "mtv",
         "LMTV_LeafspringAxle");
    axle(Tag<ChLeafspringAxle>{}, Tag<fmtv::MTV_SpringForceRear>{}, Tag<fmtv::MTV_ShockForceRear>{}, m1, "mtv",
         "MTV_LeafspringAxle1");
    axle(Tag<ChLeafspringAxle>{}, Tag<fmtv::MTV_SpringForceRear>{}, Tag<fmtv::MTV_ShockForceRear>{}, m2, "mtv",
         "MTV_LeafspringAxle2");
    axle(Tag<ChDeDionAxle>{}, Tag<duro::Duro_PPSpringForceRear>{}, Tag<duro::Duro_PPShockForceRear>{}, dr, "duro",
         "Duro_DeDionAxle");
    axle(Tag<ChToeBarDeDionAxle>{}, Tag<duro::Duro_FPPSpringForceFront>{}, Tag<duro::Duro_FPPShockForceFront>{},
         df, "duro", "Duro_ToeBarDeDionAxle");
    axle(Tag<ChPushPipeAxle>{}, Tag<unimog::U401_PPSpringForceRear>{}, Tag<unimog::U401_PPShockForceRear>{}, ur,
         "unimog", "U401_PushPipeAxle");
    axle(Tag<ChToeBarPushPipeAxle>{}, Tag<unimog::U401_FPPSpringForceFront>{},
         Tag<unimog::U401_FPPShockForceFront>{}, uf, "unimog", "U401_ToeBarPushPipeAxle");
    fmtv::MTV_Solid3LinkAxle1 t1("rear1");
    fmtv::MTV_Solid3LinkAxle2 t2("rear2");
    axle(Tag<ChSolidThreeLinkAxle>{}, Tag<fmtv::MTV_SpringForceRear>{}, Tag<fmtv::MTV_ShockForceRear>{}, t1, "mtv",
         "MTV_Solid3LinkAxle1");
    axle(Tag<ChSolidThreeLinkAxle>{}, Tag<fmtv::MTV_SpringForceRear>{}, Tag<fmtv::MTV_ShockForceRear>{}, t2, "mtv",
         "MTV_Solid3LinkAxle2");
    // UAZBUS and the CityBus toe-bar axle, after the classes above.
    uaz::UAZBUS_LeafspringAxle ul("rear");
    citybus::CityBus_ToeBarLeafspringAxle ct("front");
    uaz::UAZBUS_ToeBarLeafspringAxle ut("front");
    axle(Tag<ChLeafspringAxle>{}, Tag<uaz::UAZBUS_SpringForceRear>{}, Tag<uaz::UAZBUS_ShockForceRear>{}, ul, "uaz",
         "UAZBUS_LeafspringAxle");
    axle(Tag<ChToeBarLeafspringAxle>{}, Tag<citybus::CityBus_SpringForceFront>{},
         Tag<citybus::CityBus_ShockForceFront>{}, ct, "citybus", "CityBus_ToeBarLeafspringAxle");
    axle(Tag<ChToeBarLeafspringAxle>{}, Tag<uaz::UAZBUS_SpringForceFront>{}, Tag<uaz::UAZBUS_ShockForceFront>{}, ut,
         "uaz", "UAZBUS_ToeBarLeafspringAxle");
    // The SAE classes: their spring under "Auxiliary Spring", their leaves and rotational springs.
    auto sae_axle = [&](auto laws, auto json, auto& x, const std::string& name, const std::string& templ) {
        using L = typename decltype(laws)::type;
        using B = typename decltype(json)::type;
        Doc d = sae::leaf_doc<typename L::Spring, typename L::Shock>("uaz", name, templ, x, "Auxiliary Spring");
        sae::sae_keys(d, x);
        d.tsv(table);
        std::ofstream(file) << d.json();
        B j(file);
        auto row = [&](std::ostream& out, const std::vector<double>& v) {
            out << variant;
            for (double y : v)
                out << ',' << y;
            out << '\n';
        };
        const auto v = sae::values(x);
        const auto t = sae::sae_values(x);
        if (v.size() != 33 || t.size() != 31)
            throw std::runtime_error("unexpected column count");
        row(csv, v);
        row(sae, t);
        double worst = std::max(difference(v, sae::values(j)), difference(t, sae::sae_values(j)));
        if constexpr (steered<B>) {
            row(steering, steering_values<std::remove_reference_t<decltype(x)>>(x));
            worst = std::max(worst, difference(steering_values<std::remove_reference_t<decltype(x)>>(x), steering_values<B>(j)));
        }
        const std::shared_ptr<ChLinkRSDA::TorqueFunctor> a[4] = {x.getLatTorqueFunctorA(), x.getLatTorqueFunctorB(),
                                                                 x.getVertTorqueFunctorA(), x.getVertTorqueFunctorB()};
        const std::shared_ptr<ChLinkRSDA::TorqueFunctor> b[4] = {j.getLatTorqueFunctorA(), j.getLatTorqueFunctorB(),
                                                                 j.getVertTorqueFunctorA(), j.getVertTorqueFunctorB()};
        ChLinkRSDA rsda;
        for (int k = 0; k < 4; k++)
            for (double angle : {-0.05, 0.0, 0.013, 0.05})
                for (double vel : {-0.31, 0.0, 0.31})
                    torques << variant << ',' << k << ',' << angle << ',' << vel << ','
                            << a[k]->evaluate(0, 0, angle, vel, rsda) << ',' << b[k]->evaluate(0, 0, angle, vel, rsda)
                            << '\n';
        trip << variant << ",uaz," << name << ',' << worst << '\n';
        auto sample = [&](int element, double rest, double length, double vel) {
            auto p = element ? x.getShockForceFunctor() : x.getSpringForceFunctor();
            auto q = element ? j.getShockForceFunctor() : j.getSpringForceFunctor();
            forces << variant << ',' << element << ',' << length << ',' << vel << ','
                   << p->evaluate(0, rest, length, vel, link) << ',' << q->evaluate(0, rest, length, vel, link) << '\n';
        };
        auto* spring = dynamic_cast<typename L::Spring*>(x.getSpringForceFunctor().get());
        for (double stop : {spring->m_min_length, spring->m_max_length})
            for (int i = -10; i <= 10; i++)
                sample(0, x.getSpringRestLength(), stop + 0.01 * i, 0);
        for (double stop : {spring->m_min_length, spring->m_max_length})
            for (double length : {std::nextafter(stop, 0.0), stop, std::nextafter(stop, 1e9)})
                sample(0, x.getSpringRestLength(), length, 0);
        for (int i = -6; i <= 6; i++)
            sample(1, x.getShockRestLength(), 0.5, 0.5 * i);
        for (double vel : {-1e-3, 1e-3, -15.0, 15.0})
            sample(1, x.getShockRestLength(), 0.5, vel);
        variant++;
    };
    uaz::UAZBUS_SAELeafspringAxle sr("rear");
    sae_axle(Tag<sae::Laws<uaz::UAZBUS_AuxSpringForceRear, uaz::UAZBUS_SAEShockForceRear>>{}, Tag<SAELeafspringAxle>{},
             sr, "UAZBUS_SAELeafspringAxle", "SAELeafspringAxle");
    uaz::UAZBUS_SAEToeBarLeafspringAxle sf("front");
    sae_axle(Tag<sae::Laws<uaz::UAZBUS_AuxSpringForceFront, uaz::UAZBUS_SAEShockForceFront>>{},
             Tag<SAEToeBarLeafspringAxle>{}, sf, "UAZBUS_SAEToeBarLeafspringAxle", "SAEToeBarLeafspringAxle");
    std::remove(file.c_str());
    if (!table || !csv || !forces || !steering || !guides || !sae || !torques || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
