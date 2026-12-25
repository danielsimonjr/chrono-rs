#!/usr/bin/env bash
# Usage: bash src/tests/rust/tire-visual.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless OUT/visual.csv: the visualization assets that the JSON tire classes TMeasyTire,
# FialaTire, Pac89Tire, Pac02Tire, TMsimpleTire and RigidTire (data/vehicle/hmmwv/tire; the last with a cylinder,
# index 5, and with the contact mesh of HMMWV_RigidMeshTire_Coarse.json, index 6) and the JSON Wheel
# (data/vehicle/hmmwv/wheel/HMMWV_Wheel.json) put on their spindle. Each tire is mounted with the
# wheel on a spindle body, at a wheel offset of 0 and 0.1 m, on the left and the right side, and
# both parts take AddVisualizationAssets with PRIMITIVES, MESH and COLLISION (the mesh files are read).
# Record 0, one per tire after Initialize: 0, tire index, GetVisualizationWidth (GetWidth of a rigid tire), GetRadius [m].
# Record 1, one per tire, offset, side (0 left, 1 right) and visualization type (1 PRIMITIVES,
# 2 MESH, 3 COLLISION): 1, tire, offset, side, type, tire GetMeshFilename index (-1 empty, 0 left file,
# 1 right file), wheel GetMeshFilename index (-1 empty, 0 the rim file), shape count, then per
# shape of the spindle visual model: kind (0 cylinder, 1 triangle mesh), frame position (3) and
# quaternion (e0..e3), cylinder radius and height (0 for a mesh), then the shape count after the
# RemoveVisualizationAssets of the tire and of the wheel.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/visual.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>

#include "chrono_vehicle/wheeled_vehicle/tire/FialaTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/RigidTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"
#include "tire-visual.h"

using namespace chrono;
using namespace chrono::vehicle;

static const char* FILES[] = {"TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire", "RigidTire", "RigidMeshTire_Coarse"};

static std::shared_ptr<ChTire> make(int i) {
    std::string f = GetVehicleDataFile(std::string("hmmwv/tire/HMMWV_") + FILES[i] + ".json");
    switch (i) {
        case 0:
            return chrono_types::make_shared<TMeasyTire>(f);
        case 1:
            return chrono_types::make_shared<FialaTire>(f);
        case 2:
            return chrono_types::make_shared<Pac89Tire>(f);
        case 3:
            return chrono_types::make_shared<Pac02Tire>(f);
        case 4:
            return chrono_types::make_shared<TMsimpleTire>(f);
        default:
            return chrono_types::make_shared<RigidTire>(f);
    }
}

template <class T>
static void names(ChTire& tire, std::pair<std::string, std::string>& files) {
    if (auto* t = dynamic_cast<T*>(&tire))
        files = {t->m_meshFile_left, t->m_meshFile_right};
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    SetChronoDataPath(std::string(argv[1]) + "/data/");
    std::cout << std::setprecision(17);
    for (int i = 0; i < 7; i++)
        tirevisual::records(
            i, [i] { return make(i); },
            [] { return chrono_types::make_shared<Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json")); },
            [](ChTire& tire) {
                std::pair<std::string, std::string> files;
                names<TMeasyTire>(tire, files), names<FialaTire>(tire, files), names<Pac89Tire>(tire, files);
                names<Pac02Tire>(tire, files), names<TMsimpleTire>(tire, files), names<RigidTire>(tire, files);
                return files;
            });
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -fno-access-control -I"$here" -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$out/visual.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle \
    -lChrono_core -o "$out/visual"
"$out/visual" "$root" | grep -v "^Loaded JSON" > "$out/visual.csv"
