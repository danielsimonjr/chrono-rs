#!/usr/bin/env bash
# Usage: bash models-generic-suspension.sh BUILD OUT
# Reads the classes Generic_RigidSuspension, Generic_RigidPinnedAxle, Generic_MacPhersonStrut, Generic_SolidAxle and
# Generic_HendricksonPRIMAXX (chrono_models/vehicle/generic/suspension) and writes into OUT:
#  - generic-suspension.tsv: their parameters as the JSON keys of their templates (see models-doc.h for the columns).
#    This is rust/src/vehicle_models/generic-suspension.tsv.
#  - models-generic-suspension.csv, headerless, 17 significant digits: the variant (0 to 4, the order above), then the
#    rows of `installed` in models-suspension.h: the class itself, mounted on a fixed tilted chassis (properties T,
#    bodies B, cylinders C, spring-dampers L, massless tie rods D), and every getter of its header by name (G).
# The program stops when the C++ JSON template built from the description gives another installed suspension.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-generic-suspension.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iostream>
#include "models-suspension.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/HendricksonPRIMAXX.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/MacPhersonStrut.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidPinnedAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/RigidSuspension.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/SolidAxle.h"
#include "chrono_models/vehicle/generic/suspension/Generic_HendricksonPRIMAXX.h"
#include "chrono_models/vehicle/generic/suspension/Generic_MacPhersonStrut.h"
#include "chrono_models/vehicle/generic/suspension/Generic_RigidPinnedAxle.h"
#include "chrono_models/vehicle/generic/suspension/Generic_RigidSuspension.h"
#include "chrono_models/vehicle/generic/suspension/Generic_SolidAxle.h"

using namespace modelsusp;

#include "getters.inc"

int main(int, char** argv) {
    const std::string dir = argv[1];
    std::ofstream table(dir + "/generic-suspension.tsv"), csv(dir + "/models-generic-suspension.csv");
    csv << std::setprecision(17);
    const std::string file = std::string(argv[2]) + "/part.json";
    int variant = 0;
    auto record = [&](const Doc& d, auto& x, auto read, auto getters) {
        d.tsv(table);
        std::ofstream(file) << d.json();
        auto json = read(file);
        auto dump = [&](auto& s) {
            Rows rows = installed(s);
            getters(s, rows);
            return rows;
        };
        const Rows rows = dump(x);
        const double error = difference(rows, dump(json));
        if (error > 1e-14)
            throw std::runtime_error(d.name + ": the description gives another suspension");
        write(csv, variant++, rows);
    };
    generic::Generic_RigidSuspension r("s");
    record(rigid_doc("generic", "Generic_RigidSuspension", r, true), r, [](const std::string& f) { return RigidSuspension(f); },
           [](auto& s, Rows& rows) { getters_Generic_RigidSuspension(s, rows); });
    generic::Generic_RigidPinnedAxle p("s");
    record(pinned_doc("generic", "Generic_RigidPinnedAxle", p), p, [](const std::string& f) { return RigidPinnedAxle(f); },
           [](auto& s, Rows& rows) { getters_Generic_RigidPinnedAxle(s, rows); });
    generic::Generic_MacPhersonStrut m("s");
    record(strut_doc("generic", "Generic_MacPhersonStrut", m, true), m, [](const std::string& f) { return MacPhersonStrut(f); },
           [](auto& s, Rows& rows) { getters_Generic_MacPhersonStrut(s, rows); });
    generic::Generic_SolidAxle s("s");
    record(solid_doc("generic", "Generic_SolidAxle", s, true), s, [](const std::string& f) { return SolidAxle(f); },
           [](auto& s, Rows& rows) { getters_Generic_SolidAxle(s, rows); });
    generic::Generic_HendricksonPRIMAXX h("s");
    record(primaxx_doc("generic", "Generic_HendricksonPRIMAXX", h), h, [](const std::string& f) { return HendricksonPRIMAXX(f); },
           [](auto& s, Rows& rows) { getters_Generic_HendricksonPRIMAXX(s, rows); });
    if (!table || !csv)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle/generic/suspension"
for class in RigidSuspension RigidPinnedAxle MacPhersonStrut SolidAxle HendricksonPRIMAXX; do
    bash "$here/models-suspension-getters.sh" "$models/Generic_$class.h"
done > "$tmp/getters.inc"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$tmp" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$models/Generic_HendricksonPRIMAXX.cpp" \
    "$models/Generic_MacPhersonStrut.cpp" "$models/Generic_RigidPinnedAxle.cpp" \
    "$models/Generic_RigidSuspension.cpp" "$models/Generic_SolidAxle.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$tmp"
