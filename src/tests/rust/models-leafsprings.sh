#!/usr/bin/env bash
# Usage: bash models-leafsprings.sh BUILD OUT
# Reads CityBus_LeafspringAxle, then a block of UAZBUS_LeafspringAxle,
# CityBus_ToeBarLeafspringAxle, UAZBUS_ToeBarLeafspringAxle and
# UAZBUS_SAELeafspringAxle (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the LeafspringAxle,
#    ToeBarLeafspringAxle and SAELeafspringAxle templates (see models-doc.h for
#    the columns); the SAE class has its spring under "Auxiliary Spring", and
#    its leaf stiffness, bias and preload read back from its four rotational
#    spring functors. UAZBUS_SAEToeBarLeafspringAxle is left out: it damps
#    those springs at 0.05 times their stiffness, where both SAE templates
#    apply 0.01 and have no key for it. This is
#    rust/src/vehicle_models/leafsprings.tsv. The spring and shock functors
#    of the five classes are copies of one code. CityBus_SpringForceRear, a
#    linear spring with bump and rebound stops, is written as a linear spring
#    with its stop lengths and its stop curve in the port keys "Bump Stop
#    Curve Data" and "Rebound Stop Curve Data" of rust/src/tsda.rs. The
#    curve ends at 12500 N for 0.05 m; the C++ JSON template ignores these
#    keys and applies the default curve, which rises to 125000 N at 0.06 m.
#    CityBus_ShockForceRear is the formula of DegressiveDamperForce and is
#    written with the degressive damper keys.
#  - leafsprings.csv: the values of each class, from its getters, one row
#    each: variant, then 33 values: spindle mass [kg], COM xyz [m], inertia
#    xyz [kg.m2], radius and width [m]; axle tube mass, COM, inertia, radius;
#    spring chassis and axle points, shock chassis and axle points; axle
#    inertia [kg.m2], camber and toe angles [rad], spring free length [m].
#    Variants: 0 CityBus_LeafspringAxle, 1 UAZBUS_LeafspringAxle, 2
#    CityBus_ToeBarLeafspringAxle, 3 UAZBUS_ToeBarLeafspringAxle, 4
#    UAZBUS_SAELeafspringAxle.
#  - leafsprings-toebar.csv: the steering parts of the toe-bar classes, one
#    row each: variant, then 33 values: knuckle mass [kg], COM xyz [m],
#    inertia xyz [kg.m2], radius [m]; knuckle lower, upper and draglink points
#    xyz; draglink chassis point and tierod knuckle point xyz; tierod mass,
#    radius and inertia xyz; draglink mass, radius and inertia xyz.
#  - leafsprings-sae.csv: the leaves of the SAE class, one row: variant, then
#    31 values: front hanger, rear hanger, clamp A, clamp B and shackle points
#    xyz [m]; mass [kg] and inertia xyz [kg.m2] of the front leaf, the rear
#    leaf, the half clamp and the shackle.
#  - leafsprings-sae-torques.csv: torques [N.m] of the rotational spring
#    functors of the SAE class. Columns: variant, spring (0 lateral A, 1
#    lateral B, 2 vertical A, 3 vertical B), angle [rad] (-0.05, 0, 0.013,
#    0.05), rate [rad/s] (-0.31, 0, 0.31), torque of the class functor, torque
#    of the functor that the C++ JSON template builds.
#  - leafsprings-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension. Columns: variant, element (0 spring, 1 shock),
#    length [m], velocity [m/s], force of the class functor, force of the
#    functor that the C++ JSON template builds from the description. The
#    spring is sampled at rest every 0.01 m from 0.1 m below to 0.1 m above
#    each stop length and at each stop length and the next double on each
#    side, the shock at 13 speeds from -3 to 3 m/s and at -15, -0.001, 0.001
#    and 15 m/s, for each variant in turn.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the values of the class and of the C++ JSON
#    template.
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
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/LeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ToeBarLeafspringAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SAELeafspringAxle.h"
// The spring and shock functors are declared in the source files only.
#include "chrono_models/vehicle/citybus/CityBus_LeafspringAxle.cpp"
#include "chrono_models/vehicle/citybus/CityBus_ToeBarLeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_LeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_ToeBarLeafspringAxle.cpp"
#include "chrono_models/vehicle/uaz/UAZBUS_SAELeafspringAxle.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using A = ChLeafspringAxle;
using T = ChToeBarLeafspringAxle;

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
    if constexpr (std::is_base_of_v<T, X>) {
        d.n("Knuckle|Mass", x.getKnuckleMass());
        d.v3("Knuckle|COM", x.getLocation(T::KNUCKLE_CM));
        d.v3("Knuckle|Inertia", x.getKnuckleInertia());
        d.n("Knuckle|Radius", x.getKnuckleRadius());
        d.v3("Knuckle|Location Lower", x.getLocation(T::KNUCKLE_L));
        d.v3("Knuckle|Location Upper", x.getLocation(T::KNUCKLE_U));
        d.v3("Knuckle|Location Draglink", x.getLocation(T::KNUCKLE_DRL));
        d.n("Tierod|Mass", x.getTierodMass());
        d.v3("Tierod|Inertia", x.getTierodInertia());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Location Knuckle", x.getLocation(T::TIEROD_K));
        d.n("Draglink|Mass", x.getDraglinkMass());
        d.v3("Draglink|Inertia", x.getDraglinkInertia());
        d.n("Draglink|Radius", x.getDraglinkRadius());
        d.v3("Draglink|Location Chassis", x.getLocation(T::DRAGLINK_C));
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

using S = ChSAELeafspringAxle;
using Torque = utils::LinearSpringDamperTorque;

static Torque* torque(const std::shared_ptr<ChLinkRSDA::TorqueFunctor>& f) {
    auto* t = dynamic_cast<Torque*>(f.get());
    if (!t)
        throw std::runtime_error("unexpected torque functor");
    return t;
}

// The leaf keys of the SAELeafspringAxle template. The class builds its four
// rotational springs from the stiffness of each half times the square of its
// arm (clamp A to front hanger, clamp B to shackle), with damping 0.01 times
// the stiffness, as the template does; the keys are read back from the
// functors, and a class that the template cannot express stops the generator.
template <class X>
static void sae_keys(Doc& d, X& x) {
    auto *va = torque(x.getVertTorqueFunctorA()), *vb = torque(x.getVertTorqueFunctorB());
    auto *la = torque(x.getLatTorqueFunctorA()), *lb = torque(x.getLatTorqueFunctorB());
    const ChVector3d ra = x.getLocation(S::CLAMP_A) - x.getLocation(S::FRONT_HANGER);
    const ChVector3d rb = x.getLocation(S::CLAMP_B) - x.getLocation(S::SHACKLE);
    const double a2 = std::pow(ra.Length(), 2.0), b2 = std::pow(rb.Length(), 2.0);
    const double kva = va->m_k / a2, kvb = vb->m_k / b2, kla = la->m_k / a2, klb = lb->m_k / b2;
    const double bias = kvb / kva, preload = 2 * va->m_P * va->m_k / ra.x();
    auto near = [](double a, double b) { return std::abs(a - b) <= 1e-12 * std::max(std::abs(a), std::abs(b)); };
    bool damped = true;
    for (auto* t : {va, vb, la, lb})
        damped = damped && near(t->m_c, 0.01 * t->m_k);
    if (!damped || !near(klb, bias * kla) || la->m_P != 0 || lb->m_P != 0 ||
        !near(vb->m_P, preload / 2 * rb.x() / vb->m_k))
        throw std::runtime_error("rotational springs that the SAE template cannot express");
    d.v3("Leafspring|Location Front Hanger", x.getLocation(S::FRONT_HANGER));
    d.v3("Leafspring|Location Rear Hanger", x.getLocation(S::REAR_HANGER));
    d.v3("Leafspring|Location Clamp A", x.getLocation(S::CLAMP_A));
    d.v3("Leafspring|Location Clamp B", x.getLocation(S::CLAMP_B));
    d.v3("Leafspring|Location Shackle", x.getLocation(S::SHACKLE));
    d.n("Leafspring|Vertical Stiffness", kva + kvb);
    d.n("Leafspring|Stiffness Bias", bias);
    d.n("Leafspring|Lateral Stiffness", kla + klb);
    d.n("Leafspring|Vertical Preload Force", preload);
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

static std::vector<double> toebar_values(T& x) {
    std::vector<double> v{x.getKnuckleMass()};
    push(v, x.getLocation(T::KNUCKLE_CM));
    push(v, x.getKnuckleInertia());
    v.push_back(x.getKnuckleRadius());
    for (auto p : {T::KNUCKLE_L, T::KNUCKLE_U, T::KNUCKLE_DRL, T::DRAGLINK_C, T::TIEROD_K})
        push(v, x.getLocation(p));
    v.push_back(x.getTierodMass());
    v.push_back(x.getTierodRadius());
    push(v, x.getTierodInertia());
    v.push_back(x.getDraglinkMass());
    v.push_back(x.getDraglinkRadius());
    push(v, x.getDraglinkInertia());
    return v;
}

// Points, masses and inertias of the leaves of an SAE class.
static std::vector<double> sae_values(S& x) {
    std::vector<double> v;
    for (auto p : {S::FRONT_HANGER, S::REAR_HANGER, S::CLAMP_A, S::CLAMP_B, S::SHACKLE})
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

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/leafsprings.csv"),
        forces_csv(dir + "/leafsprings-forces.csv"), toebar(dir + "/leafsprings-toebar.csv"),
        sae(dir + "/leafsprings-sae.csv"), torques(dir + "/leafsprings-sae-torques.csv"), trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces_csv, &toebar, &sae, &torques, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    int variant = 0;
    auto record = [&](const std::string& vehicle, const std::string& name, auto& x, auto& j, auto* spring) {
        const auto v = values(x);
        if (v.size() != 33)
            throw std::runtime_error("unexpected column count");
        csv << variant;
        for (double y : v)
            csv << ',' << y;
        csv << '\n';
        double worst = difference(v, values(j));
        using X = std::remove_reference_t<decltype(x)>;
        if constexpr (std::is_base_of_v<T, X>) {
            const auto t = toebar_values(x);
            if (t.size() != 33)
                throw std::runtime_error("unexpected toe-bar column count");
            toebar << variant;
            for (double y : t)
                toebar << ',' << y;
            toebar << '\n';
            worst = std::max(worst, difference(t, toebar_values(j)));
        }
        if constexpr (std::is_base_of_v<S, X>) {
            const auto t = sae_values(x);
            if (t.size() != 31)
                throw std::runtime_error("unexpected SAE column count");
            sae << variant;
            for (double y : t)
                sae << ',' << y;
            sae << '\n';
            worst = std::max(worst, difference(t, sae_values(j)));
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
        }
        trip << variant << ',' << vehicle << ',' << name << ',' << worst << '\n';
        auto sample = [&](int element, double rest, double length, double vel) {
            auto a = element ? x.getShockForceFunctor() : x.getSpringForceFunctor();
            auto b = element ? j.getShockForceFunctor() : j.getSpringForceFunctor();
            forces_csv << variant << ',' << element << ',' << length << ',' << vel << ','
                       << a->evaluate(0, rest, length, vel, link) << ',' << b->evaluate(0, rest, length, vel, link)
                       << '\n';
        };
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
    auto leaf = [&](const std::string& vehicle, const std::string& name, auto& x, auto laws) {
        using Spring = typename decltype(laws)::Spring;
        using Shock = typename decltype(laws)::Shock;
        Doc d = leaf_doc<Spring, Shock>(vehicle, name, "LeafspringAxle", x);
        d.tsv(table);
        std::ofstream(file) << d.json();
        LeafspringAxle j(file);
        record(vehicle, name, x, j, dynamic_cast<Spring*>(x.getSpringForceFunctor().get()));
    };
    auto toe = [&](const std::string& vehicle, const std::string& name, auto& x, auto laws) {
        using Spring = typename decltype(laws)::Spring;
        using Shock = typename decltype(laws)::Shock;
        Doc d = leaf_doc<Spring, Shock>(vehicle, name, "ToeBarLeafspringAxle", x);
        d.tsv(table);
        std::ofstream(file) << d.json();
        ToeBarLeafspringAxle j(file);
        record(vehicle, name, x, j, dynamic_cast<Spring*>(x.getSpringForceFunctor().get()));
    };
    using namespace citybus;
    using namespace uaz;
    CityBus_LeafspringAxle c("rear");
    leaf("citybus", "CityBus_LeafspringAxle", c, Laws<CityBus_SpringForceRear, CityBus_ShockForceRear>{});
    // Block of the UAZBUS leafspring axle and the toe-bar axles.
    UAZBUS_LeafspringAxle u("rear");
    leaf("uaz", "UAZBUS_LeafspringAxle", u, Laws<UAZBUS_SpringForceRear, UAZBUS_ShockForceRear>{});
    CityBus_ToeBarLeafspringAxle ct("front");
    toe("citybus", "CityBus_ToeBarLeafspringAxle", ct, Laws<CityBus_SpringForceFront, CityBus_ShockForceFront>{});
    UAZBUS_ToeBarLeafspringAxle ut("front");
    toe("uaz", "UAZBUS_ToeBarLeafspringAxle", ut, Laws<UAZBUS_SpringForceFront, UAZBUS_ShockForceFront>{});
    // UAZBUS_SAEToeBarLeafspringAxle is left out: its rotational springs are
    // damped at 0.05 times their stiffness (and lateral B at 0.05 times the
    // stiffness of A), where the SAE templates of C++ and of the port apply
    // 0.01 and have no key for it.
    UAZBUS_SAELeafspringAxle us("rear");
    {
        using L = Laws<UAZBUS_AuxSpringForceRear, UAZBUS_SAEShockForceRear>;
        Doc d = leaf_doc<L::Spring, L::Shock>("uaz", "UAZBUS_SAELeafspringAxle", "SAELeafspringAxle", us, "Auxiliary Spring");
        sae_keys(d, us);
        d.tsv(table);
        std::ofstream(file) << d.json();
        SAELeafspringAxle j(file);
        record("uaz", "UAZBUS_SAELeafspringAxle", us, j, dynamic_cast<L::Spring*>(us.getSpringForceFunctor().get()));
    }
    std::remove(file.c_str());
    if (!table || !csv || !forces_csv || !toebar || !sae || !torques || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
