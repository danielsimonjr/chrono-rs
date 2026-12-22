#!/usr/bin/env bash
# Usage: bash models-leafsprings.sh BUILD OUT
# Reads CityBus_LeafspringAxle (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: its parameters, as the JSON keys of the LeafspringAxle
#    template (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/leafsprings.tsv. CityBus_SpringForceRear, a
#    linear spring with bump and rebound stops, is written as a linear spring
#    with its stop lengths and its stop curve in the port keys "Bump Stop
#    Curve Data" and "Rebound Stop Curve Data" of rust/src/tsda.rs. The
#    curve ends at 12500 N for 0.05 m; the C++ JSON template ignores these
#    keys and applies the default curve, which rises to 125000 N at 0.06 m.
#    CityBus_ShockForceRear is the formula of DegressiveDamperForce and is
#    written with the degressive damper keys.
#  - leafsprings.csv: the values of the class, from its getters, on one row:
#    variant, then 33 values: spindle mass [kg], COM xyz [m], inertia xyz
#    [kg.m2], radius and width [m]; axle tube mass, COM, inertia, radius;
#    spring chassis and axle points, shock chassis and axle points; axle
#    inertia [kg.m2], camber and toe angles [rad], spring free length [m].
#    Variant 0 is CityBus_LeafspringAxle.
#  - leafsprings-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension. Columns: variant, element (0 spring, 1 shock),
#    length [m], velocity [m/s], force of the class functor, force of the
#    functor that the C++ JSON template builds from the description. The
#    spring is sampled at rest every 0.01 m from 0.1 m below to 0.1 m above
#    each stop length and at each stop length and the next double on each
#    side, the shock at 13 speeds from -3 to 3 m/s and at -15, -0.001, 0.001
#    and 15 m/s.
#  - roundtrip.csv: the largest difference, relative to max(1, |value|),
#    between the values of the class and of the C++ JSON template.
# The build needs Chrono_vehicle; the model source is compiled here.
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
// The spring and shock functors are declared in the source file only.
#include "chrono_models/vehicle/citybus/CityBus_LeafspringAxle.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using A = ChLeafspringAxle;

static Doc leaf_doc(const std::string& vehicle, const std::string& name, A& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "LeafspringAxle");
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
    d.v3("Spring|Location Chassis", x.getLocation(A::SPRING_C));
    d.v3("Spring|Location Axle", x.getLocation(A::SPRING_A));
    auto* s = dynamic_cast<citybus::CityBus_SpringForceRear*>(x.getSpringForceFunctor().get());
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
    auto* c = dynamic_cast<citybus::CityBus_ShockForceRear*>(x.getShockForceFunctor().get());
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

static double difference(const std::vector<double>& a, const std::vector<double>& b) {
    double worst = a.size() == b.size() ? 0 : 1e300;
    for (size_t i = 0; i < a.size() && i < b.size(); i++)
        worst = std::max(worst, std::abs(a[i] - b[i]) / std::max(1.0, std::abs(b[i])));
    return worst;
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/leafsprings.csv"),
        forces(dir + "/leafsprings-forces.csv"), trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    citybus::CityBus_LeafspringAxle x("rear");
    Doc d = leaf_doc("citybus", "CityBus_LeafspringAxle", x);
    d.tsv(table);
    std::ofstream(file) << d.json();
    LeafspringAxle j(file);
    const auto v = values(x);
    if (v.size() != 33)
        throw std::runtime_error("unexpected column count");
    csv << 0;
    for (double y : v)
        csv << ',' << y;
    csv << '\n';
    trip << "0,citybus,CityBus_LeafspringAxle," << difference(v, values(j)) << '\n';
    auto sample = [&](int element, double rest, double length, double vel) {
        auto a = element ? x.getShockForceFunctor() : x.getSpringForceFunctor();
        auto b = element ? j.getShockForceFunctor() : j.getSpringForceFunctor();
        forces << 0 << ',' << element << ',' << length << ',' << vel << ','
               << a->evaluate(0, rest, length, vel, link) << ',' << b->evaluate(0, rest, length, vel, link) << '\n';
    };
    auto* s = dynamic_cast<citybus::CityBus_SpringForceRear*>(x.getSpringForceFunctor().get());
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
    std::remove(file.c_str());
    if (!table || !csv || !forces || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
