#!/usr/bin/env bash
# Usage: bash models-wishbones.sh BUILD OUT
# Reads the double wishbone classes of the Sedan and HMMWV models
# (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the DoubleWishbone
#    template (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/wishbones.tsv. The spring and shock functors are
#    written with models-tsda.h. HMMWV_ShockForce, a damper whose rates change
#    with the direction of motion and with the length (hydraulic bump outside
#    12.76 to 16.48 in), has no JSON form: its midstroke rates are written as
#    a damping curve through (-10, -10 c), (0, 0) and (10, 10 r) m/s, which
#    matches the class between the bump lengths for speeds up to 10 m/s. The
#    linear bump stops of Sedan_DoubleWishbone (set_stops with twice the spring
#    rate) have no JSON form either: the description keeps the stop lengths,
#    which the template fills with the default stop curve.
#  - wishbones.csv: the values of each class, from its getters. Columns:
#    variant, then 88 values: for the spindle mass [kg], COM xyz [m], inertia
#    xyz [kg.m2], radius and width [m]; for the upright, the upper and the
#    lower control arms mass, COM, moments and products of inertia, radius,
#    and for the arms the chassis front, chassis back and upright points;
#    tierod bodies flag (1 or 0), then tierod mass, radius and inertia xyz
#    (zero without tierod bodies); tierod chassis and upright points, spring
#    chassis and arm points, shock chassis and arm points; axle inertia
#    [kg.m2], camber and toe angles [rad], spring free length [m].
#    Variants: 0 Sedan_DoubleWishbone, 1 HMMWV_DoubleWishboneFront and
#    2 HMMWV_DoubleWishboneRear (both without tierod bodies, the default of
#    the HMMWV).
#  - wishbones-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension as ChLinkTSDA applies them. Columns: variant,
#    element (0 spring, 1 shock), length [m], velocity [m/s], force of the
#    class functor, force of the functor that the C++ JSON template builds
#    from the description. The spring is sampled at rest from 0.25 m below to
#    0.25 m above its free length, across both stops; the shock at nine
#    speeds from -1 to 1 m/s and at the lengths 0.30, 0.37 and 0.45 m, below,
#    inside and above the bump window of the HMMWV.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the geometry of the class and that of the C++
#    JSON template built from the exported keys.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-wishbones.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/DoubleWishbone.h"
#include "chrono_models/vehicle/sedan/Sedan_DoubleWishbone.h"
// The HMMWV shock functor is declared in the source file only.
#include "chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishbone.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using W = ChDoubleWishbone;

static void body(Doc& d, const std::string& p, double mass, const ChVector3d& com, const ChVector3d& moments,
                 const ChVector3d& products, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|COM", com);
    d.v3(p + "|Moments of Inertia", moments);
    d.v3(p + "|Products of Inertia", products);
    d.n(p + "|Radius", radius);
}

static Doc wishbone_doc(const std::string& vehicle, const std::string& name, W& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "DoubleWishbone");
    d.b("Vehicle-Frame Inertia", x.m_vehicle_frame_inertia);
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    d.n("Spindle|Mass", x.getSpindleMass());
    d.v3("Spindle|COM", x.getLocation(W::SPINDLE));
    d.v3("Spindle|Inertia", x.getSpindleInertia());
    d.n("Spindle|Radius", x.getSpindleRadius());
    d.n("Spindle|Width", x.getSpindleWidth());
    body(d, "Upright", x.getUprightMass(), x.getLocation(W::UPRIGHT), x.getUprightInertiaMoments(),
         x.getUprightInertiaProducts(), x.getUprightRadius());
    body(d, "Upper Control Arm", x.getUCAMass(), x.getLocation(W::UCA_CM), x.getUCAInertiaMoments(),
         x.getUCAInertiaProducts(), x.getUCARadius());
    d.v3("Upper Control Arm|Location Chassis Front", x.getLocation(W::UCA_F));
    d.v3("Upper Control Arm|Location Chassis Back", x.getLocation(W::UCA_B));
    d.v3("Upper Control Arm|Location Upright", x.getLocation(W::UCA_U));
    body(d, "Lower Control Arm", x.getLCAMass(), x.getLocation(W::LCA_CM), x.getLCAInertiaMoments(),
         x.getLCAInertiaProducts(), x.getLCARadius());
    d.v3("Lower Control Arm|Location Chassis Front", x.getLocation(W::LCA_F));
    d.v3("Lower Control Arm|Location Chassis Back", x.getLocation(W::LCA_B));
    d.v3("Lower Control Arm|Location Upright", x.getLocation(W::LCA_U));
    if (x.getUCABushingData() || x.getLCABushingData() || x.getTierodBushingData())
        throw std::runtime_error("bushings are not exported");
    if (x.UseTierodBodies()) {
        d.n("Tierod|Mass", x.getTierodMass());
        d.n("Tierod|Radius", x.getTierodRadius());
        d.v3("Tierod|Inertia", x.getTierodInertia());
    }
    d.v3("Tierod|Location Chassis", x.getLocation(W::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(W::TIEROD_U));
    d.v3("Spring|Location Chassis", x.getLocation(W::SPRING_C));
    d.v3("Spring|Location Arm", x.getLocation(W::SPRING_A));
    modeldoc::spring(d, "Spring", x.getSpringForceFunctor().get(), x.getSpringRestLength());
    d.v3("Shock|Location Chassis", x.getLocation(W::SHOCK_C));
    d.v3("Shock|Location Arm", x.getLocation(W::SHOCK_A));
    auto shock = x.getShockForceFunctor();
    if (auto* h = dynamic_cast<hmmwv::HMMWV_ShockForce*>(shock.get()))
        d.t("Shock|Damping Curve Data", {{-10, -10 * h->m_ms_compr}, {0, 0}, {10, 10 * h->m_ms_rebound}});
    else
        modeldoc::damper(d, "Shock", shock.get());
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

static std::vector<double> values(W& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(W::SPINDLE));
    push(v, x.getSpindleInertia());
    v.push_back(x.getSpindleRadius());
    v.push_back(x.getSpindleWidth());
    auto part = [&](double m, W::PointId com, const ChVector3d& mo, const ChVector3d& pr, double r) {
        v.push_back(m);
        push(v, x.getLocation(com));
        push(v, mo);
        push(v, pr);
        v.push_back(r);
    };
    part(x.getUprightMass(), W::UPRIGHT, x.getUprightInertiaMoments(), x.getUprightInertiaProducts(),
         x.getUprightRadius());
    part(x.getUCAMass(), W::UCA_CM, x.getUCAInertiaMoments(), x.getUCAInertiaProducts(), x.getUCARadius());
    for (auto p : {W::UCA_F, W::UCA_B, W::UCA_U})
        push(v, x.getLocation(p));
    part(x.getLCAMass(), W::LCA_CM, x.getLCAInertiaMoments(), x.getLCAInertiaProducts(), x.getLCARadius());
    for (auto p : {W::LCA_F, W::LCA_B, W::LCA_U})
        push(v, x.getLocation(p));
    const bool bodies = x.UseTierodBodies();
    v.push_back(bodies ? 1 : 0);
    v.push_back(bodies ? x.getTierodMass() : 0);
    v.push_back(bodies ? x.getTierodRadius() : 0);
    push(v, bodies ? x.getTierodInertia() : ChVector3d(0));
    for (auto p : {W::TIEROD_C, W::TIEROD_U, W::SPRING_C, W::SPRING_A, W::SHOCK_C, W::SHOCK_A})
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
    std::ofstream table(dir + "/models.tsv"), csv(dir + "/wishbones.csv"), forces(dir + "/wishbones-forces.csv"),
        trip(dir + "/roundtrip.csv");
    for (auto* o : {&csv, &forces, &trip})
        *o << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    auto record = [&](const std::string& vehicle, const std::string& name, W& x) {
        Doc d = wishbone_doc(vehicle, name, x);
        d.tsv(table);
        std::ofstream(file) << d.json();
        DoubleWishbone j(file);
        const auto v = values(x);
        if (v.size() != 88)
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
                   << a->evaluate(0, rest, length, vel, link) << ',' << b->evaluate(0, rest, length, vel, link)
                   << '\n';
        };
        const double rest = x.getSpringRestLength();
        if (rest != j.getSpringRestLength())
            throw std::runtime_error("spring free length differs");
        for (int i = -10; i <= 10; i++)
            sample(0, rest, rest + 0.025 * i, 0);
        for (double length : {0.30, 0.37, 0.45})
            for (int i = -4; i <= 4; i++)
                sample(1, x.getShockRestLength(), length, 0.25 * i);
        variant++;
    };
    sedan::Sedan_DoubleWishbone sedan("front");
    hmmwv::HMMWV_DoubleWishboneFront front("front", false);
    hmmwv::HMMWV_DoubleWishboneRear rear("rear", false);
    record("sedan", "Sedan_DoubleWishbone", sedan);
    record("hmmwv", "HMMWV_DoubleWishboneFront", front);
    record("hmmwv", "HMMWV_DoubleWishboneRear", rear);
    std::remove(file.c_str());
    if (!table || !csv || !forces || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/sedan/Sedan_DoubleWishbone.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
