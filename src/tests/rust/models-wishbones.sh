#!/usr/bin/env bash
# Usage: bash models-wishbones.sh BUILD OUT [trucks]
# Reads the double wishbone classes of the BMW E90, Generic, HMMWV and Sedan
# models, then of the ARTcar (chrono_models/vehicle), or with the option trucks
# those of the mrole model (variants 0 and 1: mrole_DoubleWishboneFront and
# Rear, the outputs are rust/src/vehicle_models/trucks.tsv,
# models-trucks-wishbones.csv and models-trucks-wishbones-forces.csv), and
# writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the DoubleWishbone
#    template (see models-doc.h for the columns). This is
#    rust/src/vehicle_models/wishbones.tsv. The rows of the ARTcar classes go
#    to artcar.tsv instead, which is rust/src/vehicle_models/artcar.tsv. The spring and shock functors are
#    written with models-tsda.h. Two class laws have no key of the C++ JSON
#    template and take port keys of rust/src/tsda.rs: HMMWV_ShockForce (and
#    Generic_ShockForce, the same law), a
#    damper whose rates change with the direction of motion and with the
#    length (hydraulic bump outside 12.76 to 16.48 in), takes the six
#    arguments of its constructor ("Midstroke Compression Coefficient" ...
#    "Bumpstop Maximum Length"); the linear stops of Sedan_DoubleWishbone
#    (set_stops with twice the spring rate) take their bump and rebound
#    tables (also those of BMW_E90_DoubleWishbone). The C++ template is built from a second description in which
#    the HMMWV shock is its midstroke rates as a damping curve through
#    (-10, -10 c), (0, 0) and (10, 10 r) m/s; it ignores the stop tables.
#  - wishbones.csv: the values of each class, from its getters. Columns:
#    variant, then 88 values: for the spindle mass [kg], COM xyz [m], inertia
#    xyz [kg.m2], radius and width [m]; for the upright, the upper and the
#    lower control arms mass, COM, moments and products of inertia, radius,
#    and for the arms the chassis front, chassis back and upright points;
#    tierod bodies flag (1 or 0), then tierod mass, radius and inertia xyz
#    (zero without tierod bodies); tierod chassis and upright points, spring
#    chassis and arm points, shock chassis and arm points; axle inertia
#    [kg.m2], camber and toe angles [rad], spring free length [m].
#    Variants, in alphabetical order of the folder: 0 BMW_E90_DoubleWishbone
#    (with tierod bodies, as BMW_E90_Vehicle builds it), 1
#    Generic_DoubleWishbone, 2 and 3 Generic_DoubleWishboneFront and Rear
#    (without tierod bodies, the default of Generic_Vehicle), 4 and 5
#    HMMWV_DoubleWishboneFront and Rear (without tierod bodies, the default of
#    the HMMWV), 6 Sedan_DoubleWishbone, then 7 and 8
#    ARTcar_DoubleWishboneFront and Rear, whose arms and uprights have products
#    of inertia. Left out: the FEDA classes, whose air spring with bistops and shock with an internal
#    state have no template.
#  - wishbones-forces.csv: forces [N] of the spring and shock functors,
#    positive in extension as ChLinkTSDA applies them. Columns: variant,
#    element (0 spring, 1 shock), length [m], velocity [m/s], force of the
#    class functor, force of the functor that the C++ JSON template builds
#    from the description. The spring is sampled at rest from 0.25 m below to
#    0.25 m above its free length (in steps of rest / 11 instead of 0.025 m for
#    a free length below 0.275 m: the ARTcar springs), across the stops, and, for a spring with
#    stops, at each stop length and the next double on each side; the shock at nine speeds from -1 to
#    1 m/s and at -15 and 15 m/s, at the lengths 0.30, 0.37 and 0.45 m,
#    below, inside and above the bump window of the HMMWV, and for a shock
#    with a bump window at each window length and the next double outside it.
#  - wishbones-bodies.csv: each class initialized on a fixed Generic_Chassis
#    whose reference frame is the world frame, at the location (0, 0, 0).
#    One row per body that the suspension adds, in the order of the system:
#    variant, mass [kg], COM xyz [m], then the inertia tensor about the COM in
#    world axes [kg.m2]: xx, yy, zz, xy, xz, yz. The products of inertia of
#    the class reach these values through the rotation of each body.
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
#include "chrono_models/vehicle/bmw/BMW_E90_DoubleWishbone.h"
#include "chrono_models/vehicle/sedan/Sedan_DoubleWishbone.h"
#include "chrono_models/vehicle/mrole/mrole_DoubleWishbone.h"
#include "chrono_models/vehicle/artcar/ARTcar_DoubleWishbone.h"
#include "chrono_models/vehicle/generic/Generic_Chassis.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicle.h"
// The HMMWV and Generic shock functors are declared in the source files only.
#include "chrono_models/vehicle/generic/suspension/Generic_DoubleWishbone.cpp"
#include "chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishbone.cpp"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using W = ChDoubleWishbone;

// A vehicle that only owns the system of the chassis.
struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static void body(Doc& d, const std::string& p, double mass, const ChVector3d& com, const ChVector3d& moments,
                 const ChVector3d& products, double radius) {
    d.n(p + "|Mass", mass);
    d.v3(p + "|COM", com);
    d.v3(p + "|Moments of Inertia", moments);
    d.v3(p + "|Products of Inertia", products);
    d.n(p + "|Radius", radius);
}

// The six constructor arguments of HMMWV_ShockForce or Generic_ShockForce (the
// same law), or none for another functor.
template <class S>
static bool bump_shock(ChLinkTSDA::ForceFunctor* f, std::vector<double>& p) {
    auto* h = dynamic_cast<S*>(f);
    if (h)
        p = {h->m_ms_compr, h->m_ms_rebound, h->m_bs_compr, h->m_bs_rebound, h->m_min_length, h->m_max_length};
    return h;
}
static std::vector<double> bump_shock(ChLinkTSDA::ForceFunctor* f) {
    std::vector<double> p;
    bump_shock<hmmwv::HMMWV_ShockForce>(f, p) || bump_shock<generic::Generic_ShockForce>(f, p);
    return p;
}

// port: the description of the table, with the port keys of HMMWV_ShockForce;
// otherwise the description that the C++ template can read.
static Doc wishbone_doc(const std::string& vehicle, const std::string& name, W& x, bool port) {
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
    const auto h = bump_shock(shock.get());
    if (!h.empty() && port) {
        d.n("Shock|Midstroke Compression Coefficient", h[0]);
        d.n("Shock|Midstroke Rebound Coefficient", h[1]);
        d.n("Shock|Bumpstop Compression Coefficient", h[2]);
        d.n("Shock|Bumpstop Rebound Coefficient", h[3]);
        d.n("Shock|Bumpstop Minimum Length", h[4]);
        d.n("Shock|Bumpstop Maximum Length", h[5]);
    } else if (!h.empty())
        d.t("Shock|Damping Curve Data", {{-10, -10 * h[0]}, {0, 0}, {10, 10 * h[1]}});
    else
        modeldoc::damper(d, "Shock", shock.get(), port);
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

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    const bool trucks = argc > 2 && std::string(argv[2]) == "trucks";
    std::ofstream table(dir + "/models.tsv"), artcar(dir + "/artcar.tsv"), csv(dir + "/wishbones.csv"),
        forces(dir + "/wishbones-forces.csv"), trip(dir + "/roundtrip.csv"), bodies(dir + "/wishbones-bodies.csv");
    for (auto* o : {&csv, &forces, &trip, &bodies})
        *o << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    ChLinkTSDA link;
    auto initialized = [&](W& x) {
        ChSystemNSC sys;
        Bench bench(&sys);
        auto chassis = chrono_types::make_shared<generic::Generic_Chassis>("chassis", true);
        chassis->Initialize(&bench, ChCoordsys<>(), 0);
        x.Initialize(chassis, nullptr, nullptr, ChVector3d(0, 0, 0), 0, 0);
        for (auto& b : sys.GetBodies()) {
            if (b == chassis->GetBody())
                continue;
            const ChMatrix33<> a(b->GetRot());
            const ChMatrix33<> j = a * b->GetInertia() * a.transpose();
            bodies << variant << ',' << b->GetMass() << ',' << b->GetPos().x() << ',' << b->GetPos().y() << ','
                   << b->GetPos().z() << ',' << j(0, 0) << ',' << j(1, 1) << ',' << j(2, 2) << ',' << j(0, 1)
                   << ',' << j(0, 2) << ',' << j(1, 2) << '\n';
        }
    };
    auto record = [&](const std::string& vehicle, const std::string& name, W& x) {
        wishbone_doc(vehicle, name, x, true).tsv(vehicle == "artcar" ? artcar : table);
        std::ofstream(file) << wishbone_doc(vehicle, name, x, false).json();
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
        // Steps of 0.025 m, or rest / 11 for a spring shorter than 0.275 m, so that every length is positive.
        const double dl = std::min(0.025, rest / 11);
        for (int i = -10; i <= 10; i++)
            sample(0, rest, rest + dl * i, 0);
        auto* s = dynamic_cast<utils::SpringForce*>(x.getSpringForceFunctor().get());
        if (!s)
            throw std::runtime_error("unexpected spring functor");
        if (s->m_stops)
            for (double stop : {s->m_min_length, s->m_max_length})
                for (double length : {std::nextafter(stop, 0.0), stop, std::nextafter(stop, 1e9)})
                    sample(0, rest, length, 0);
        std::vector<double> lengths{0.30, 0.37, 0.45};
        const auto h = bump_shock(x.getShockForceFunctor().get());
        if (!h.empty())
            lengths.insert(lengths.end(), {std::nextafter(h[4], 0.0), h[4], h[5], std::nextafter(h[5], 1e9)});
        for (double length : lengths) {
            for (int i = -4; i <= 4; i++)
                sample(1, x.getShockRestLength(), length, 0.25 * i);
            for (double vel : {-15.0, 15.0})
                sample(1, x.getShockRestLength(), length, vel);
        }
        initialized(x);
        variant++;
    };
    bmw::BMW_E90_DoubleWishbone b("rear", true);
    generic::Generic_DoubleWishbone n("front");
    generic::Generic_DoubleWishboneFront nf("front", false);
    generic::Generic_DoubleWishboneRear nr("rear", false);
    hmmwv::HMMWV_DoubleWishboneFront hf("front", false);
    hmmwv::HMMWV_DoubleWishboneRear hr("rear", false);
    sedan::Sedan_DoubleWishbone s("front");
    mrole::mrole_DoubleWishboneFront mf("front");
    mrole::mrole_DoubleWishboneRear mr("rear");
    artcar::ARTcar_DoubleWishboneFront af("front");
    artcar::ARTcar_DoubleWishboneRear ar("rear");
    if (trucks) {
        record("mrole", "mrole_DoubleWishboneFront", mf);
        record("mrole", "mrole_DoubleWishboneRear", mr);
    } else {
        record("bmw", "BMW_E90_DoubleWishbone", b);
        record("generic", "Generic_DoubleWishbone", n);
        record("generic", "Generic_DoubleWishboneFront", nf);
        record("generic", "Generic_DoubleWishboneRear", nr);
        record("hmmwv", "HMMWV_DoubleWishboneFront", hf);
        record("hmmwv", "HMMWV_DoubleWishboneRear", hr);
        record("sedan", "Sedan_DoubleWishbone", s);
        record("artcar", "ARTcar_DoubleWishboneFront", af);
        record("artcar", "ARTcar_DoubleWishboneRear", ar);
    }
    std::remove(file.c_str());
    if (!table || !artcar || !csv || !forces || !trip || !bodies)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/sedan/Sedan_DoubleWishbone.cpp" \
    "$models/bmw/BMW_E90_DoubleWishbone.cpp" "$models/artcar/ARTcar_DoubleWishbone.cpp" \
    "$models/mrole/mrole_DoubleWishbone.cpp" "$models/generic/Generic_Chassis.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" ${3:+"$3"}
