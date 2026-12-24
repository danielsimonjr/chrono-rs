#!/usr/bin/env bash
# Usage: bash models-reduced.sh BUILD OUT
# Reads the reduced double wishbone classes of the HMMWV, mrole and Generic models
# (chrono_models/vehicle) and writes into OUT:
#  - models.tsv: their parameters, as the JSON keys of the
#    DoubleWishboneReduced template (see models-doc.h for the columns). This
#    is rust/src/vehicle_models/reduced.tsv; the Generic rows go to
#    generic-reduced.tsv, which is rust/src/vehicle_models/generic-reduced.tsv.
#  - reduced.csv: the values of each class, from its getters. Columns: variant,
#    kind, then 53 values: kind 0 DoubleWishboneReduced: spindle mass [kg],
#    COM xyz [m], inertia xyz [kg.m2], radius and width [m]; upright mass,
#    COM, inertia, radius; upper arm chassis front, chassis back and upright
#    points, lower arm likewise; tierod chassis and upright points; shock
#    chassis and upright points; axle inertia [kg.m2], camber and toe angles
#    [rad]; spring free length [m], spring rate [N/m] and damping coefficient
#    [N.s/m] of the shock.
#    Variants count the rows from 0: 0 and 1 HMMWV_DoubleWishboneReducedFront
#    and Rear, 2 and 3 mrole_DoubleWishboneReducedFront and Rear, 4 and 5
#    Generic_DoubleWishboneReducedFront and Rear.
#    CityBus_SolidAxleFront and Rear are left out: they do not override the
#    trackbar getters of ChSolidAxle (getTrackbarMass, getTrackbarRadius,
#    getTrackbarInertia), so they are abstract and cannot be constructed.
#  - roundtrip.csv: per variant, the largest difference, relative to
#    max(1, |value|), between the class and the C++ JSON template built from
#    the exported keys.
# The program reads protected members of the force functor, so it is built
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-reduced.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include "models-doc.h"
#include "models-tsda.h"

#include "chrono_vehicle/wheeled_vehicle/suspension/DoubleWishboneReduced.h"
#include "chrono_models/vehicle/hmmwv/suspension/HMMWV_DoubleWishboneReduced.h"
#include "chrono_models/vehicle/mrole/mrole_DoubleWishboneReduced.h"
#include "chrono_models/vehicle/generic/suspension/Generic_DoubleWishboneReduced.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using R = ChDoubleWishboneReduced;

static void push(std::vector<double>& v, const ChVector3d& x) {
    v.push_back(x.x());
    v.push_back(x.y());
    v.push_back(x.z());
}

// The shock of a reduced wishbone: a linear spring and damper without preload or stops.
static utils::LinearSpringDamperForce& shock(R& x) {
    auto* f = dynamic_cast<utils::LinearSpringDamperForce*>(x.getShockForceFunctor().get());
    if (!f || f->m_P != 0 || f->m_stops)
        throw std::runtime_error("unexpected reduced shock functor");
    return *f;
}

static void spindle(Doc& d, double mass, const ChVector3d& com, const ChVector3d& inertia, double radius, double width) {
    d.n("Spindle|Mass", mass);
    d.v3("Spindle|COM", com);
    d.v3("Spindle|Inertia", inertia);
    d.n("Spindle|Radius", radius);
    d.n("Spindle|Width", width);
}

static Doc reduced_doc(const std::string& vehicle, const std::string& name, R& x) {
    Doc d;
    modeldoc::header(d, vehicle, name, "Suspension", "DoubleWishboneReduced");
    d.n("Camber Angle (deg)", x.getCamberAngle() * CH_RAD_TO_DEG);
    d.n("Toe Angle (deg)", x.getToeAngle() * CH_RAD_TO_DEG);
    spindle(d, x.getSpindleMass(), x.getLocation(R::SPINDLE), x.getSpindleInertia(), x.getSpindleRadius(),
            x.getSpindleWidth());
    d.n("Upright|Mass", x.getUprightMass());
    d.v3("Upright|COM", x.getLocation(R::UPRIGHT));
    d.v3("Upright|Inertia", x.getUprightInertia());
    d.n("Upright|Radius", x.getUprightRadius());
    d.v3("Upper Control Arm|Location Chassis Front", x.getLocation(R::UCA_F));
    d.v3("Upper Control Arm|Location Chassis Back", x.getLocation(R::UCA_B));
    d.v3("Upper Control Arm|Location Upright", x.getLocation(R::UCA_U));
    d.v3("Lower Control Arm|Location Chassis Front", x.getLocation(R::LCA_F));
    d.v3("Lower Control Arm|Location Chassis Back", x.getLocation(R::LCA_B));
    d.v3("Lower Control Arm|Location Upright", x.getLocation(R::LCA_U));
    d.v3("Tierod|Location Chassis", x.getLocation(R::TIEROD_C));
    d.v3("Tierod|Location Upright", x.getLocation(R::TIEROD_U));
    d.v3("Shock|Location Chassis", x.getLocation(R::SHOCK_C));
    d.v3("Shock|Location Upright", x.getLocation(R::SHOCK_U));
    d.n("Shock|Free Length", x.getSpringRestLength());
    d.n("Shock|Spring Coefficient", shock(x).m_k);
    d.n("Shock|Damping Coefficient", shock(x).m_c);
    d.n("Axle|Inertia", x.getAxleInertia());
    return d;
}

static std::vector<double> reduced_values(R& x) {
    std::vector<double> v{x.getSpindleMass()};
    push(v, x.getLocation(R::SPINDLE));
    push(v, x.getSpindleInertia());
    v.push_back(x.getSpindleRadius());
    v.push_back(x.getSpindleWidth());
    v.push_back(x.getUprightMass());
    push(v, x.getLocation(R::UPRIGHT));
    push(v, x.getUprightInertia());
    v.push_back(x.getUprightRadius());
    for (auto p : {R::UCA_F, R::UCA_B, R::UCA_U, R::LCA_F, R::LCA_B, R::LCA_U, R::TIEROD_C, R::TIEROD_U, R::SHOCK_C,
                   R::SHOCK_U})
        push(v, x.getLocation(p));
    for (double y : {x.getAxleInertia(), x.getCamberAngle(), x.getToeAngle(), x.getSpringRestLength(), shock(x).m_k,
                     shock(x).m_c})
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
    std::ofstream table(dir + "/models.tsv"), generic(dir + "/generic-reduced.tsv"), csv(dir + "/reduced.csv"),
        trip(dir + "/roundtrip.csv");
    csv << std::setprecision(17);
    trip << std::setprecision(17);
    int variant = 0;
    const std::string file = dir + "/part.json";
    auto record = [&](int kind, const Doc& d, const std::vector<double>& cls, const std::vector<double>& json) {
        d.tsv(d.vehicle == "generic" ? generic : table);
        csv << variant << ',' << kind;
        for (size_t i = 0; i < 53; i++)
            csv << ',' << (i < cls.size() ? cls[i] : 0.0);
        csv << '\n';
        trip << variant++ << ',' << d.vehicle << ',' << d.name << ',' << difference(cls, json) << '\n';
    };
    auto reduced = [&](const std::string& v, const std::string& n, R& x) {
        Doc d = reduced_doc(v, n, x);
        std::ofstream(file) << d.json();
        DoubleWishboneReduced j(file);
        record(0, d, reduced_values(x), reduced_values(j));
    };
    hmmwv::HMMWV_DoubleWishboneReducedFront hf("front");
    hmmwv::HMMWV_DoubleWishboneReducedRear hr("rear");
    mrole::mrole_DoubleWishboneReducedFront mf("front");
    mrole::mrole_DoubleWishboneReducedRear mr("rear");
    reduced("hmmwv", "HMMWV_DoubleWishboneReducedFront", hf);
    reduced("hmmwv", "HMMWV_DoubleWishboneReducedRear", hr);
    reduced("mrole", "mrole_DoubleWishboneReducedFront", mf);
    reduced("mrole", "mrole_DoubleWishboneReducedRear", mr);
    generic::Generic_DoubleWishboneReducedFront gf("front");
    generic::Generic_DoubleWishboneReducedRear gr("rear");
    reduced("generic", "Generic_DoubleWishboneReducedFront", gf);
    reduced("generic", "Generic_DoubleWishboneReducedRear", gr);
    std::remove(file.c_str());
    if (!table || !generic || !csv || !trip)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for class in hmmwv/suspension/HMMWV_DoubleWishboneReduced mrole/mrole_DoubleWishboneReduced \
    generic/suspension/Generic_DoubleWishboneReduced; do
    sources+=("$models/$class.cpp")
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
