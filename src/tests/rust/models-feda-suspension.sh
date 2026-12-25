#!/usr/bin/env bash
# Usage: bash models-feda-suspension.sh BUILD OUT
# Reads FEDA_DoubleWishboneFront and FEDA_DoubleWishboneRear (chrono_models/vehicle/feda) and writes into OUT:
#  - feda-suspension.tsv: their parameters for the ride height 2 and the damper mode 2 as the JSON keys of the
#    DoubleWishbone template and the port keys of rust/src/tsda.rs for AirCoilSpringBistopForce, which no C++ template
#    reads. This is rust/src/vehicle_models/feda-suspension.tsv.
#  - models-feda-suspension.csv, headerless, 17 significant digits: the variant (0 to 4 front, 5 to 9 rear, with the
#    constructor arguments ride height and damper mode of MODES), then the rows of `installed` and the getters (G) in
#    models-suspension.h.
#  - models-feda-strut.csv, headerless, 17 significant digits: a mass over a fixed body on the spring and the shock of
#    each variant: EULER_IMPLICIT_LINEARIZED steps of 1 ms for the first length, mass and speed of RUNS: from 8 mm above
#    the bump stop, from past the rebound stop, and a light fast mass. Columns: variant, run, step, height [m] and speed
#    [m/s] of the mass, force [N] of the spring and of the shock, after each tenth step.
# Left out: the damper mode 1, whose shock (FEDA_ShockODE) has internal states.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-feda-suspension.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iostream>
#include "models-suspension.h"
// The functors are declared in the source file only.
#include "chrono_models/vehicle/feda/FEDA_DoubleWishbone.cpp"

using namespace modelsusp;

#include "getters.inc"

// Ride height and damper mode; the constructor clamps the ride height to 0 to 2.
const int MODES[5][2] = {{2, 2}, {0, 2}, {1, 3}, {-3, 3}, {7, 2}};

static Doc feda_doc(const std::string& name, DW& x) {
    return wishbone_doc(
        "feda", name, x,
        [&](Doc& d) {
            auto& f = dynamic_cast<feda::AirCoilSpringBistopForce&>(*x.getSpringForceFunctor());
            utils::LinearSpringForce probe(0);
            probe.enable_stops(0, 1);
            if (modeldoc::table(f.m_bump) != modeldoc::table(probe.m_bump) ||
                modeldoc::table(f.m_rebound) != modeldoc::table(probe.m_rebound))
                throw std::runtime_error("other stop curves than those of enable_stops");
            d.n("Spring|Free Length", x.getSpringRestLength());
            d.n("Spring|Spring Coefficient", f.m_k);
            d.n("Spring|Preload", f.m_coilSpringF0);
            d.n("Spring|Minimum Length", f.m_min_length);
            d.n("Spring|Maximum Length", f.m_max_length);
            d.n("Spring|Air Spring Pressure", f.m_P0);
            d.n("Spring|Air Spring Piston Radius", f.m_piston_radius);
            d.n("Spring|Air Spring Column Height", f.m_cylinder_compression_length);
            d.n("Spring|Air Spring Exponent", f.m_kappa);
        },
        [&](Doc& d) { modeldoc::damper(d, "Shock", x.getShockForceFunctor().get()); });
}

// First length [m], mass [kg] and speed [m/s].
const double RUNS[3][3] = {{0.5, 2500, -1.2}, {0.7, 2500, -1.2}, {0.66, 300, -8}};

static void strut(std::ostream& o, int variant, DW& x, int run) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto ground = chrono_types::make_shared<ChBody>(), mass = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    mass->SetMass(RUNS[run][1]);
    mass->SetPos(ChVector3d(0, 0, RUNS[run][0]));
    mass->SetPosDt(ChVector3d(0, 0, RUNS[run][2]));
    sys.AddBody(ground);
    sys.AddBody(mass);
    auto spring = chrono_types::make_shared<ChLinkTSDA>(), shock = chrono_types::make_shared<ChLinkTSDA>();
    for (auto& l : {spring, shock}) {
        l->Initialize(ground, mass, true, VNULL, VNULL);
        sys.AddLink(l);
    }
    spring->SetRestLength(x.getSpringRestLength());
    spring->RegisterForceFunctor(x.getSpringForceFunctor());
    shock->RegisterForceFunctor(x.getShockForceFunctor());
    if (sys.GetTimestepperType() != ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED)
        throw std::runtime_error("other timestepper");
    for (int step = 1; step <= 200; step++) {
        sys.DoStepDynamics(1e-3);
        if (step % 10)
            continue;
        o << variant << ',' << run << ',' << step << ',' << mass->GetPos().z() << ',' << mass->GetPosDt().z() << ',' << spring->GetForce()
          << ',' << shock->GetForce() << '\n';
    }
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/feda-suspension.tsv"), csv(dir + "/models-feda-suspension.csv"),
        struts(dir + "/models-feda-strut.csv");
    csv << std::setprecision(17);
    struts << std::setprecision(17);
    int variant = 0;
    auto record = [&](auto make, const std::string& name) {
        auto standard = make("s", 2, 2);
        feda_doc(name, *standard).tsv(table);
        for (auto& m : MODES) {
            auto x = make("s", m[0], m[1]);
            Rows rows = installed(*x);
            getters_FEDA_DoubleWishbone(*x, rows);
            write(csv, variant, rows);
            for (int run = 0; run < 3; run++)
                strut(struts, variant, *x, run);
            variant++;
        }
    };
    record([](auto... a) { return chrono_types::make_shared<feda::FEDA_DoubleWishboneFront>(a...); }, "FEDA_DoubleWishboneFront");
    record([](auto... a) { return chrono_types::make_shared<feda::FEDA_DoubleWishboneRear>(a...); }, "FEDA_DoubleWishboneRear");
    if (!table || !csv || !struts)
        throw std::runtime_error("failed to write the outputs");
}
CPP
bash "$here/models-suspension-getters.sh" "$root/src/chrono_models/vehicle/feda/FEDA_DoubleWishbone.h" > "$tmp/getters.inc"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
