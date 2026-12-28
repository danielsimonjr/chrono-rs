#!/usr/bin/env bash
# Usage: bash models-feda-tire.sh BUILD OUT
# Reads the compiled FEDA_Pac02Tire (chrono_models/vehicle/feda) and writes into OUT:
#  - feda.tsv: the description of the class with the pressure of its constructor (ChTire m_pressure 0 Pa), as
#    the keys of the Pac02Tire template (columns of models-doc.h). This is rust/src/vehicle_models/feda.tsv.
#  - pressure.csv: FEDA_Pac02Tire::SetMFParams picks one of four TIR files by the inflation pressure, converted
#    from Pa to psi with 0.145038 psi/kPa: below 50 psi the 40 psi file, below 65 the 60 psi file, below 82.5
#    the 70 psi file, else the 95 psi file. Columns: pressure [Pa], index of the file (0 to 3, from the nominal
#    load FNOMIN of the loaded file: 16929, 21674, 24046 or 29912 N). The inputs include all three
#    boundaries and the doubles immediately above and below them.
#  - sweep.csv: four prescribed-state FEDA variants, 40/60/95/70 psi, then the pressure and camber
#    regression of pac02-regression.h. Rebuild at 47d2a9b0d1 to reproduce the two archived CSVs.
# Set PAC02_CORE_ONLY=1 on Linux to build the required Vehicle units directly against Chrono_core.
#  - roundtrip.csv: per variant, the largest difference, relative to max(1, |value|), between the sweep of the
#    class and that of the C++ Pac02Tire template built from the description with the TIR file of the variant.
#    These four descriptors reference the same TIR as the class. The synthetic pressure sweep separately
#    compares TIR coefficients with independently supplied inline JSON coefficients.
# The constructor argument pressure_level of FEDA_Pac02Tire is not used: the file follows the pressure only.
# The program reads private members, so it is built with -fno-access-control; the model source is compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-feda-tire.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include "tire-handling-rig.h"
#include "models-doc.h"

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_models/vehicle/feda/FEDA_Pac02Tire.h"

using namespace chrono;
using namespace chrono::vehicle;
using modeldoc::Doc;
using feda::FEDA_Pac02Tire;

static const char* files[4] = {"feda/tires/335_65R22_5_G275MSA_40psi.tir", "feda/tires/335_65R22_5_G275MSA_60psi.tir",
                               "feda/tires/335_65R22_5_G275MSA_70psi.tir", "feda/tires/335_65R22_5_G275MSA_95psi.tir"};

// Initialize a tire on a bare rim so that SetMFParams runs.
template <class T>
std::shared_ptr<T> initialized(std::shared_ptr<T> tire, std::shared_ptr<ChSystemNSC>& keep, double gravity = -9.81) {
    keep = chrono_types::make_shared<ChSystemNSC>();
    keep->SetGravitationalAcceleration({0, 0, gravity});
    auto spindle = chrono_types::make_shared<ChSpindle>();
    keep->AddBody(spindle);
    auto rim = chrono_types::make_shared<rig::Rim>();
    rim->Initialize(nullptr, spindle, LEFT);
    tire->Initialize(rim);
    return tire;
}

static std::shared_ptr<FEDA_Pac02Tire> make(double pressure) {
    auto t = chrono_types::make_shared<FEDA_Pac02Tire>("tire");
    t->SetPressure(pressure);
    return t;
}

// Index of the loaded file, from its nominal load.
static int loaded(double pressure) {
    std::shared_ptr<ChSystemNSC> keep;
    double f = initialized(make(pressure), keep)->m_par.FNOMIN;
    for (int i = 0; i < 4; i++)
        if (f == std::vector<double>{16929, 21674, 24046, 29912}[i])
            return i;
    throw std::runtime_error("unknown TIR file");
}

template <class T>
std::string sweep(int variant, std::shared_ptr<T> tire, std::vector<rig::Row> (*rows)(double) = rig::sweep) {
    std::ostringstream o;
    o << std::setprecision(17);
    auto bristles = [&] {
        ChVector2d v(0, 0);
        tire->GetInternalStates(v);
        return v;
    };
    auto internal = [&] {
        return std::array<double, 2>{tire->GetLongitudinalSlip_internal(), tire->GetSlipAngle_internal()};
    };
    rig::run(o, variant, tire, LEFT, bristles, internal, rows);
    return o.str();
}

static double difference(const std::string& a, const std::string& b) {
    std::istringstream x(a), y(b);
    double worst = 0;
    std::string p, q;
    while (std::getline(x, p, ',') && std::getline(y, q, ','))
        worst = std::max(worst, std::abs(std::stod(p) - std::stod(q)) / std::max(1.0, std::abs(std::stod(q))));
    return (x.good() || y.good()) ? 1e300 : worst;
}

#include "pac02-regression.h"

int main(int, char** argv) {
    const std::string dir = argv[1];
    SetVehicleDataPath(std::string(argv[2]) + "/");
    std::ofstream table(dir + "/feda.tsv"), csv(dir + "/sweep.csv"), trip(dir + "/roundtrip.csv"),
        levels(dir + "/pressure.csv");
    trip << std::setprecision(17);
    levels << std::setprecision(17);
    const double psi = 6894.76;
    std::shared_ptr<ChSystemNSC> keep;
    {
        auto t = initialized(make(0), keep);
        Doc d;
        modeldoc::header(d, "feda", "FEDA_Pac02Tire", "Tire", "Pac02Tire");
        d.n("Mass", t->GetTireMass());
        d.v3("Inertia", t->GetTireInertia());
        d.n("Coefficient of Friction", t->m_mu0);
        d.s("TIR Specification File", files[0]);
        d.tsv(table);
    }
    std::vector<double> pressures{0, -1, 40 * psi, 60 * psi, 70 * psi, 95 * psi, 1e12};
    for (double limit : {50.0, 65.0, 82.5}) {
        // The pressure whose conversion (p / 1000) * 0.145038 first reaches the limit.
        double p = limit / 0.145038 * 1000;
        while ((p / 1000) * 0.145038 >= limit)
            p = std::nextafter(p, 0.0);
        while ((p / 1000) * 0.145038 < limit)
            p = std::nextafter(p, 1e300);
        pressures.insert(pressures.end(), {std::nextafter(p, 0.0), p, std::nextafter(p, 1e300)});
    }
    const int expected[] = {0, 0, 0, 1, 2, 3, 3, 0, 1, 1, 1, 2, 2, 2, 3, 3};
    for (size_t i = 0; i < pressures.size(); ++i) {
        const int file = loaded(pressures[i]);
        pac02::check(file == expected[i], "unexpected pressure selection");
        levels << pressures[i] << ',' << file << '\n';
    }
    const double variants[] = {0, 60 * psi, 100 * psi, 70 * psi};
    const int index[] = {0, 1, 3, 2};
    for (int v = 0; v < 4; v++) {
        if (loaded(variants[v]) != index[v])
            throw std::runtime_error("variant pressure loads another file");
        const std::string c = sweep(v, make(variants[v]));
        Doc d;
        modeldoc::header(d, "feda", "FEDA_Pac02Tire", "Tire", "Pac02Tire");
        auto t = initialized(make(variants[v]), keep);
        d.n("Mass", t->GetTireMass());
        d.v3("Inertia", t->GetTireInertia());
        d.n("Coefficient of Friction", t->m_mu0);
        d.s("TIR Specification File", files[index[v]]);
        const std::string file = dir + "/doc.json";
        std::ofstream(file) << d.json();
        trip << v << ",feda,FEDA_Pac02Tire," << difference(c, sweep(v, chrono_types::make_shared<Pac02Tire>(file)))
             << '\n';
        std::remove(file.c_str());
        csv << c;
    }
    pac02::regression(csv, argv[3], argv[4]);
    if (!table || !csv || !trip || !levels)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
vehicle=(-lChrono_vehicle)
if [[ ${PAC02_CORE_ONLY:-0} == 1 ]]; then
    base="$root/src/chrono_vehicle"
    wheel="$base/wheeled_vehicle"
    vehicle=(-ffunction-sections -fdata-sections -Wl,--gc-sections -DCH_API_COMPILE_VEHICLE
        "$base"/{ChPart,ChSubsysDefs,ChVehicleDataPath,ChWorldFrame,ChTerrain}.cpp
        "$wheel"/{ChSpindle,ChWheel,ChTire}.cpp "$wheel"/tire/{ChForceElementTire,ChPac02Tire,Pac02Tire}.cpp)
fi
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/feda/FEDA_Pac02Tire.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" "${vehicle[@]}" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$root/data/vehicle" "$root/rust/tests" "$tmp"
awk -F, 'NF != 26 || $11 != 1 {bad=1} END {exit bad || NR != 704}' "$out/sweep.csv"
