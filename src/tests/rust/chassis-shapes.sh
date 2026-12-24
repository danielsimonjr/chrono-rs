#!/usr/bin/env bash
# Usage: bash chassis-shapes.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The visualization and collision queries of every RigidChassis and RigidChassisRear file of data/vehicle, in the order
# of rust/tests/rigid_chassis.rs, on the real classes. Headerless shapes.csv, 17 significant digits:
#   file index, HasCollision, HasPrimitives, HasMesh, then the number of shapes on the body after
#   SetVisualizationType(PRIMITIVES), MESH and COLLISION;
#   then one row per shape: file index, type (1 PRIMITIVES, 2 MESH, 3 COLLISION), kind (0 sphere, 1 box, 2 cylinder,
#   3 triangle mesh), frame position xyz and rotation e0..e3, radius, height, box lengths xyz (0 where unused).
# A file whose collision mesh does not exist in the data directory is not read by the C++ class; its row holds the
# index alone.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
files=$(sed -n 's/^    "\(.*\.json\)",$/\1/p' "$repo/rust/tests/rigid_chassis.rs")
cat > "$out/chassis.cpp" <<'CPP'
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/RigidChassis.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class C>
static void run(int index, const std::string& file) {
    C c(file);
    c.m_body = chrono_types::make_shared<ChBodyAuxRef>();
    std::string rows;
    int counts[3];
    for (int t = 1; t <= 3; t++) {
        c.SetVisualizationType(static_cast<VisualizationType>(t));
        counts[t - 1] = 0;
        if (!c.m_body->GetVisualModel())
            continue;
        for (const auto& s : c.m_body->GetVisualModel()->GetShapeInstances()) {
            counts[t - 1]++;
            int kind = 3;
            double r = 0, h = 0;
            ChVector3d l(0);
            if (auto o = std::dynamic_pointer_cast<ChVisualShapeSphere>(s.shape)) {
                kind = 0;
                r = o->GetRadius();
            } else if (auto b = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape)) {
                kind = 1;
                l = b->GetLengths();
            } else if (auto y = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape)) {
                kind = 2;
                r = y->GetRadius();
                h = y->GetHeight();
            }
            const auto& p = s.frame.GetPos();
            const auto& q = s.frame.GetRot();
            char line[400];
            std::snprintf(line, sizeof line, "%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", index,
                          t, kind, p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), r, h, l.x(), l.y(), l.z());
            rows += line;
        }
    }
    std::printf("%d,%d,%d,%d,%d,%d,%d\n%s", index, c.HasCollision(), c.HasPrimitives(), c.HasMesh(), counts[0], counts[1],
                counts[2], rows.c_str());
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    for (int i = 2; i < argc; i++) {
        const std::string file = GetVehicleDataFile(argv[i]);
        std::ifstream f(file);
        std::string text((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        bool found = true;
        for (size_t at = 0; (at = text.find(".obj\"", at)) != std::string::npos; at++) {
            size_t start = text.rfind('"', at) + 1;
            found = found && std::filesystem::exists(GetChronoDataFile(text.substr(start, at + 4 - start)));
        }
        if (!found)
            std::printf("%d\n", i - 2);
        else if (text.find("RigidChassisRear") != std::string::npos)
            run<RigidChassisRear>(i - 2, file);
        else
            run<RigidChassis>(i - 2, file);
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -fno-access-control $abi -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$out" -isystem "$eigen" \
    "$out/chassis.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core \
    -o "$out/chassis"
# shellcheck disable=SC2086
"$out/chassis" "$repo/data" $files 2> "$out/log.txt" | grep -v '^Loaded' > "$out/shapes.csv"
