#!/usr/bin/env bash
# Usage: bash models-man.sh BUILD OUT
# Reads the axle classes of the MAN trucks (chrono_models/vehicle/man/suspension):
# MAN_5t_BellcrankSolid3LinkAxle, MAN_5t_Solid3LinkAxle, MAN_7t_Solid3LinkAxle,
# MAN_10t_Front1Axle and MAN_10t_Front2Axle, and writes, headerless, with 17
# significant digits:
#  - models.tsv: the parameters of each class as keys of the SolidThreeLinkAxle
#    and SolidBellcrankThreeLinkAxle templates (see models-doc.h for the
#    columns), committed as rust/src/vehicle_models/man.tsv. The spring functor
#    k1 d + k2 d |d| takes the port key "Quadratic Spring Coefficient" of
#    rust/src/tsda.rs for k2; the classes that multiply both terms by a scale
#    (0.749 for the 7t, 0.934239016 for the 10t) have the scaled coefficients.
#    Its stop curve, applied in bump and in rebound, takes the port keys "Bump
#    Stop Curve Data" and "Rebound Stop Curve Data", and the shock with a
#    coefficient per stroke those of the four-argument DegressiveDamperForce.
#  - man-suspensions.csv: variant (the order above), then 93 values: spindle
#    mass, COM xyz, inertia xyz, radius and width, tube mass, COM xyz, inertia
#    xyz and radius, spring chassis and axle points, shock chassis and axle
#    points, axle inertia, camber and toe [rad], spring rest length; mass,
#    inertia, chassis and axle points of the triangle and of the longitudinal
#    link; then, zero for the unsteered axles, mass, inertia, COM, lower,
#    upper and tie rod points of the knuckle, mass, inertia, axle and tie rod
#    points of the bell crank, mass, inertia, steering and bell crank points of
#    the drag link and mass and inertia of the tie rod. SI units.
#  - man-suspensions-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension. Columns: variant, element (0 spring, 1 shock),
#    length [m], velocity [m/s], force. The spring is sampled at rest every
#    0.01 m from 0.1 m below to 0.1 m above each stop length, at each stop
#    length and the next double on each side, at the rest length and 0.05 m on
#    each side of it; the shock at 13 speeds from -3 to 3 m/s and at -15,
#    -0.001, 0.001 and 15 m/s.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the 93 values of the class and those of the C++
#    JSON template that reads the description (without the port keys, which the
#    template ignores).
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-man.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <type_traits>
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/SolidBellcrankThreeLinkAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidThreeLinkAxle.h"
// The spring functors are declared in the source files only.
#include "chrono_models/vehicle/man/suspension/MAN_10t_Front1Axle.cpp"
#include "chrono_models/vehicle/man/suspension/MAN_10t_Front2Axle.cpp"
#include "chrono_models/vehicle/man/suspension/MAN_5t_BellcrankSolid3LinkAxle.cpp"
#include "chrono_models/vehicle/man/suspension/MAN_5t_Solid3LinkAxle.cpp"
#include "chrono_models/vehicle/man/suspension/MAN_7t_Solid3LinkAxle.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;

template <class B>
constexpr bool steered = std::is_base_of_v<ChSolidBellcrankThreeLinkAxle, B>;

// The factor of both spring terms, where the functor has one.
template <class S>
static auto scale(const S& s, int) -> decltype(s.m_scale) {
    return s.m_scale;
}
template <class S>
static double scale(const S&, long) {
    return 1;
}

// B is the Chrono template of the class, S its spring functor. Without `port` the port keys are left out.
template <class B, class S>
static Doc axle_doc(const std::string& name, B& x, bool port) {
    Doc d;
    modeldoc::header(d, "man", name, "Suspension", x.GetTemplateName());
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(B::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    d.n("Axle Tube|Mass", x.getAxleTubeMass());
    d.v3("Axle Tube|COM", x.getAxleTubeCOM());
    d.v3("Axle Tube|Inertia", x.getAxleTubeInertia());
    d.n("Axle Tube|Radius", x.getAxleTubeRadius());
    if constexpr (steered<B>) {
        d.n("Knuckle|Mass", x.getKnuckleMass());
        d.v3("Knuckle|COM", x.getLocation(B::KNUCKLE_CM));
        d.v3("Knuckle|Inertia", x.getKnuckleInertia());
        d.v3("Knuckle|Location Lower", x.getLocation(B::KNUCKLE_L));
        d.v3("Knuckle|Location Upper", x.getLocation(B::KNUCKLE_U));
        d.v3("Knuckle|Location Tierod", x.getLocation(B::KNUCKLE_T));
        d.n("Bellcrank|Mass", x.getBellcrankMass());
        d.v3("Bellcrank|Inertia", x.getBellcrankInertia());
        d.v3("Bellcrank|Location Axle", x.getLocation(B::BELLCRANK_A));
        d.v3("Bellcrank|Location Tierod", x.getLocation(B::BELLCRANK_T));
        d.n("Draglink|Mass", x.getDraglinkMass());
        d.v3("Draglink|Inertia", x.getDraglinkInertia());
        d.v3("Draglink|Location Steering", x.getLocation(B::DRAGLINK_S));
        d.v3("Draglink|Location Bellcrank", x.getLocation(B::BELLCRANK_D));
        d.n("Tierod|Mass", x.getTierodMass());
        d.v3("Tierod|Inertia", x.getTierodInertia());
    }
    d.n("Triangular Link|Mass", x.getTriangleMass());
    d.v3("Triangular Link|Inertia", x.getTriangleInertia());
    d.v3("Triangular Link|Location Chassis", x.getLocation(B::TRIANGLE_C));
    d.v3("Triangular Link|Location Axle", x.getLocation(B::TRIANGLE_A));
    d.n("Longitudinal Link|Mass", x.getLinkMass());
    d.v3("Longitudinal Link|Inertia", x.getLinkInertia());
    d.v3("Longitudinal Link|Location Chassis", x.getLocation(B::LINK_C));
    d.v3("Longitudinal Link|Location Axle", x.getLocation(B::LINK_A));
    d.v3("Spring|Location Chassis", x.getLocation(B::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(B::SPRING_A));
    auto* s = dynamic_cast<S*>(x.getSpringForceFunctor().get());
    if (!s)
        throw std::runtime_error("unexpected spring functor");
    d.n("Spring|Free Length", x.getSpringRestLength());
    d.n("Spring|Spring Coefficient", scale(*s, 0) * s->m_spring_constant1);
    if (port)
        d.n("Spring|Quadratic Spring Coefficient", scale(*s, 0) * s->m_spring_constant2);
    d.n("Spring|Minimum Length", s->m_min_length);
    d.n("Spring|Maximum Length", s->m_max_length);
    if (port) {
        // The class applies its one curve in bump and in rebound.
        d.t("Spring|Bump Stop Curve Data", modeldoc::table(s->m_bump));
        d.t("Spring|Rebound Stop Curve Data", modeldoc::table(s->m_bump));
    }
    d.v3("Shock|Location Chassis", x.getLocation(B::SHOCK_C));
    d.v3("Shock|Location Axle", x.getLocation(B::SHOCK_A));
    modeldoc::damper(d, "Shock", x.getShockForceFunctor().get(), port);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    for (int i = 0; i < 3; i++)
        v.push_back(x[i]);
}

template <class B>
static std::vector<double> values(B& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(B::SPINDLE));
    push(v, x.getSpindleInertia());
    v.insert(v.end(), {x.getSpindleRadius(), x.getSpindleWidth(), x.getAxleTubeMass()});
    push(v, x.getAxleTubeCOM());
    push(v, x.getAxleTubeInertia());
    v.push_back(x.getAxleTubeRadius());
    for (auto p : {B::SPRING_C, B::SPRING_A, B::SHOCK_C, B::SHOCK_A})
        push(v, x.getLocation(p));
    v.insert(v.end(), {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength()});
    v.push_back(x.getTriangleMass());
    push(v, x.getTriangleInertia());
    push(v, x.getLocation(B::TRIANGLE_C));
    push(v, x.getLocation(B::TRIANGLE_A));
    v.push_back(x.getLinkMass());
    push(v, x.getLinkInertia());
    push(v, x.getLocation(B::LINK_C));
    push(v, x.getLocation(B::LINK_A));
    if constexpr (steered<B>) {
        v.push_back(x.getKnuckleMass());
        push(v, x.getKnuckleInertia());
        for (auto p : {B::KNUCKLE_CM, B::KNUCKLE_L, B::KNUCKLE_U, B::KNUCKLE_T})
            push(v, x.getLocation(p));
        v.push_back(x.getBellcrankMass());
        push(v, x.getBellcrankInertia());
        push(v, x.getLocation(B::BELLCRANK_A));
        push(v, x.getLocation(B::BELLCRANK_T));
        v.push_back(x.getDraglinkMass());
        push(v, x.getDraglinkInertia());
        push(v, x.getLocation(B::DRAGLINK_S));
        push(v, x.getLocation(B::BELLCRANK_D));
        v.push_back(x.getTierodMass());
        push(v, x.getTierodInertia());
    }
    v.resize(93, 0.0);
    return v;
}

template <class T>
struct Tag {
    using type = T;
};

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/man-suspensions.csv"),
        forces(dir + "/man-suspensions-forces.csv"), trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    int variant = 0;
    auto axle = [&](auto base, auto json, auto spring, auto& x, const std::string& name) {
        using B = typename decltype(base)::type;
        using S = typename decltype(spring)::type;
        B& b = x;
        axle_doc<B, S>(name, b, true).tsv(table);
        std::ofstream(file) << axle_doc<B, S>(name, b, false).json();
        typename decltype(json)::type j(file);
        const auto v = values<B>(b), w = values<B>(j);
        double worst = 0;
        csv << variant;
        for (size_t i = 0; i < v.size(); i++) {
            csv << ',' << v[i];
            worst = std::max(worst, std::abs(v[i] - w[i]) / std::max(1.0, std::abs(v[i])));
        }
        csv << '\n';
        trip << variant << ',' << name << ',' << worst << '\n';
        auto sample = [&](int element, double rest, double length, double vel) {
            auto f = element ? b.getShockForceFunctor() : b.getSpringForceFunctor();
            forces << variant << ',' << element << ',' << length << ',' << vel << ','
                   << f->evaluate(0, rest, length, vel, link) << '\n';
        };
        auto* s = dynamic_cast<S*>(b.getSpringForceFunctor().get());
        const double rest = b.getSpringRestLength();
        for (double stop : {s->m_min_length, s->m_max_length})
            for (int i = -10; i <= 10; i++)
                sample(0, rest, stop + 0.01 * i, 0);
        for (double stop : {s->m_min_length, s->m_max_length})
            for (double length : {std::nextafter(stop, 0.0), stop, std::nextafter(stop, 1e9)})
                sample(0, rest, length, 0);
        for (double length : {rest - 0.05, rest, rest + 0.05})
            sample(0, rest, length, 0);
        for (int i = -6; i <= 6; i++)
            sample(1, b.getShockRestLength(), 0.5, 0.5 * i);
        for (double vel : {-1e-3, 1e-3, -15.0, 15.0})
            sample(1, b.getShockRestLength(), 0.5, vel);
        variant++;
    };
    man::MAN_5t_BellcrankSolid3LinkAxle f5("front");
    man::MAN_5t_Solid3LinkAxle r5("rear");
    man::MAN_7t_Solid3LinkAxle r7("rear");
    man::MAN_10t_Front1Axle f1("front1");
    man::MAN_10t_Front2Axle f2("front2");
    Tag<ChSolidBellcrankThreeLinkAxle> bell;
    Tag<SolidBellcrankThreeLinkAxle> bell_json;
    Tag<ChSolidThreeLinkAxle> solid;
    Tag<SolidThreeLinkAxle> solid_json;
    axle(bell, bell_json, Tag<man::MAN_5t_SpringForceFront>{}, f5, "MAN_5t_BellcrankSolid3LinkAxle");
    axle(solid, solid_json, Tag<man::MAN_5t_SpringForceRear>{}, r5, "MAN_5t_Solid3LinkAxle");
    axle(solid, solid_json, Tag<man::MAN_7t_SpringForceRear>{}, r7, "MAN_7t_Solid3LinkAxle");
    axle(bell, bell_json, Tag<man::MAN_10t_SpringForceFront1>{}, f1, "MAN_10t_Front1Axle");
    axle(bell, bell_json, Tag<man::MAN_10t_SpringForceFront2>{}, f2, "MAN_10t_Front2Axle");
    std::remove(file.c_str());
    if (!table || !csv || !forces || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
