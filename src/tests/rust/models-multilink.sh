#!/usr/bin/env bash
# Usage: bash models-multilink.sh BUILD OUT
# Reads Generic_MultiLink and Sedan_MultiLink (chrono_models/vehicle) and
# writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the MultiLink template
#    (see models-doc.h for the columns), with the spring and shock functors of
#    models-tsda.h. This is rust/src/vehicle_models/multilink.tsv.
#  - multilink.csv: the values of each class, from its getters, one row each
#    (variant 0 Generic_MultiLink, 1 Sedan_MultiLink):
#    variant, then 96 values: spindle mass [kg], COM xyz [m], inertia xyz
#    [kg.m2], radius and width [m]; upright mass, COM, inertia, radius; upper
#    arm mass, COM, inertia, radius, chassis front, chassis back and upright
#    points; for the lateral link and then the trailing link mass, COM,
#    inertia, radius, chassis and upright points, universal joint axes on the
#    chassis and link sides; tierod chassis and upright points; spring chassis
#    and link points, shock chassis and link points; axle inertia [kg.m2],
#    camber and toe angles [rad], spring free length [m].
#    Variant 0 is Sedan_MultiLink.
#  - multilink-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension. Columns: variant, element (0 spring, 1 shock),
#    length [m], velocity [m/s], force of the class functor, force of the
#    functor that the C++ JSON template builds from the description. The
#    spring is sampled at rest 0.25 m on each side of its free length, the
#    shock at nine speeds from -1 to 1 m/s.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-multilink.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/MultiLink.h"
#include "chrono_models/vehicle/generic/suspension/Generic_MultiLink.h"
#include "chrono_models/vehicle/sedan/Sedan_MultiLink.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using L = ChMultiLink;

static void link_doc(Doc& d, const std::string& p, L& x, double mass, L::PointId com, const ChVector3d& inertia,
                     double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|COM", x.getLocation(com));
    d.v3(p + "|Inertia", inertia);
    d.n(p + "|Radius", radius);
}

static Doc multilink_doc(const std::string& vehicle, const std::string& name, L& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "MultiLink");
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(L::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    link_doc(d, "Upright", x, x.getUprightMass(), L::UPRIGHT, x.getUprightInertia(), x.getUprightRadius());
    link_doc(d, "Upper Arm", x, x.getUpperArmMass(), L::UA_CM, x.getUpperArmInertia(), x.getUpperArmRadius());
    d.v3("Upper Arm|Location Chassis Front", x.getLocation(L::UA_F));
    d.v3("Upper Arm|Location Chassis Back", x.getLocation(L::UA_B));
    d.v3("Upper Arm|Location Upright", x.getLocation(L::UA_U));
    link_doc(d, "Lateral", x, x.getLateralMass(), L::LAT_CM, x.getLateralInertia(), x.getLateralRadius());
    d.v3("Lateral|Location Chassis", x.getLocation(L::LAT_C));
    d.v3("Lateral|Location Upright", x.getLocation(L::LAT_U));
    d.v3("Lateral|Universal Joint Axis Chassis", x.getDirection(L::UNIV_AXIS_CHASSIS_LAT));
    d.v3("Lateral|Universal Joint Axis Link", x.getDirection(L::UNIV_AXIS_LINK_LAT));
    link_doc(d, "Trailing Link", x, x.getTrailingLinkMass(), L::TL_CM, x.getTrailingLinkInertia(),
             x.getTrailingLinkRadius());
    d.v3("Trailing Link|Location Chassis", x.getLocation(L::TL_C));
    d.v3("Trailing Link|Location Upright", x.getLocation(L::TL_U));
    d.v3("Trailing Link|Universal Joint Axis Chassis", x.getDirection(L::UNIV_AXIS_CHASSIS_TL));
    d.v3("Trailing Link|Universal Joint Axis Link", x.getDirection(L::UNIV_AXIS_LINK_TL));
    if (x.UseTierodBodies() || x.getTierodBushingData())
        throw std::runtime_error("tierod bodies are not exported");
    d.v3("Tierod|Location Chassis", x.getLocation(L::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(L::TIEROD_U));
    d.v3("Spring|Location Chassis", x.getLocation(L::SPRING_C));
    d.v3("Spring|Location Link", x.getLocation(L::SPRING_L));
    if (!modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength()))
        throw std::runtime_error("spring stops without a JSON form");
    d.v3("Shock|Location Chassis", x.getLocation(L::SHOCK_C));
    d.v3("Shock|Location Link", x.getLocation(L::SHOCK_L));
    modeldoc::damper(d, "Shock", x.getShockForceFunctor().get());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

static std::vector<double> values(L& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(L::SPINDLE));
    push(v, x.getSpindleInertia());
    v.push_back(x.getSpindleRadius());
    v.push_back(x.getSpindleWidth());
    auto part = [&](double m, L::PointId com, const ChVector3d& inertia, double r) {
        v.push_back(m);
        push(v, x.getLocation(com));
        push(v, inertia);
        v.push_back(r);
    };
    part(x.getUprightMass(), L::UPRIGHT, x.getUprightInertia(), x.getUprightRadius());
    part(x.getUpperArmMass(), L::UA_CM, x.getUpperArmInertia(), x.getUpperArmRadius());
    for (auto p : {L::UA_F, L::UA_B, L::UA_U})
        push(v, x.getLocation(p));
    part(x.getLateralMass(), L::LAT_CM, x.getLateralInertia(), x.getLateralRadius());
    for (auto p : {L::LAT_C, L::LAT_U})
        push(v, x.getLocation(p));
    for (auto a : {L::UNIV_AXIS_CHASSIS_LAT, L::UNIV_AXIS_LINK_LAT})
        push(v, x.getDirection(a));
    part(x.getTrailingLinkMass(), L::TL_CM, x.getTrailingLinkInertia(), x.getTrailingLinkRadius());
    for (auto p : {L::TL_C, L::TL_U})
        push(v, x.getLocation(p));
    for (auto a : {L::UNIV_AXIS_CHASSIS_TL, L::UNIV_AXIS_LINK_TL})
        push(v, x.getDirection(a));
    for (auto p : {L::TIEROD_C, L::TIEROD_U, L::SPRING_C, L::SPRING_L, L::SHOCK_C, L::SHOCK_L})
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
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/multilink.csv"), forces(dir + "/multilink-forces.csv"),
        trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &trip})
        *o << std::setprecision(17);
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    int variant = 0;
    auto record = [&](const std::string& vehicle, const std::string& name, ChMultiLink& x) {
    Doc d = multilink_doc(vehicle, name, x);
    d.tsv(table);
    std::ofstream(file) << d.json();
    MultiLink j(file);
    const auto v = values(x);
    if (v.size() != 96)
        throw std::runtime_error("unexpected column count");
    csv << variant;
    for (double y : v)
        csv << ',' << y;
    csv << '\n';
    trip << variant << ',' << vehicle << ',' << name << ',' << difference(v, values(j)) << '\n';
    auto sample = [&](int element, double rest, double length, double vel) {
        auto a = element ? x.getShockForceFunctor() : x.getSpringForceFunctor();
        auto b = element ? j.getShockForceFunctor() : j.getSpringForceFunctor();
        forces << variant << ',' << element << ',' << length << ',' << vel << ','
               << a->evaluate(0, rest, length, vel, link) << ',' << b->evaluate(0, rest, length, vel, link) << '\n';
    };
    const double rest = x.getSpringRestLength();
    for (int i = -10; i <= 10; i++)
        sample(0, rest, rest + 0.025 * i, 0);
    for (int i = -4; i <= 4; i++)
        sample(1, x.getShockRestLength(), 0.37, 0.25 * i);
    variant++;
    };
    generic::Generic_MultiLink g("rear");
    sedan::Sedan_MultiLink s("rear");
    record("generic", "Generic_MultiLink", g);
    record("sedan", "Sedan_MultiLink", s);
    std::remove(file.c_str());
    if (!table || !csv || !forces || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/sedan/Sedan_MultiLink.cpp" \
    "$models/generic/suspension/Generic_MultiLink.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
