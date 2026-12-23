#!/usr/bin/env bash
# Usage: bash peri-fill-layers.sh BUILD OUT
# The real layered ChPeridynamics::FillBox with three ChMatterPeriBB layers
# of x thickness 1.0, 0.75 and 1.0 m in a 3 x 1 x 0.5 m box (spacing 0.5,
# rotated frame, density 800, horizon factor 2.5, collision factor 0.375).
# Each CSV row is case, index, position, mass, volume, volume size,
# boundary flag, then one 0/1 membership flag per layer. Case 0 has no
# jitter; case 1 has randomness 0.35 after ChRandom::SetSeed(11). The
# interfaces are at x = 1.0, 1.75 and 1.75 m (ChPeridynamics.cpp:294 adds
# only the previous thickness), and a cell that only touches an interface is
# shared (ChPeridynamics.cpp:308 compares with >=).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-fill-layers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChRandom.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include <fstream>
#include <iomanip>
using namespace chrono;
using namespace chrono::peridynamics;

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    ChCoordsys<> frame(ChVector3d(2, -3, 1), QuatFromAngleAxis(0.7, ChVector3d(1, 2, 2).GetNormalized()));
    for (int id = 0; id < 2; id++) {
        ChRandom::SetSeed(11);
        ChPeridynamics cloud;
        std::vector<std::shared_ptr<ChMatterPeriBB>> m(3);
        std::vector<std::pair<std::shared_ptr<ChMatterPeriBase>, double>> layers;
        double t[3] = {1.0, 0.75, 1.0};
        for (int k = 0; k < 3; k++) {
            m[k] = chrono_types::make_shared<ChMatterPeriBB>();
            cloud.AddMatter(m[k]);
            layers.push_back({m[k], t[k]});
        }
        cloud.FillBox(layers, ChVector3d(3.0, 1.0, 0.5), 0.5, 800., frame, 2.5, 0.375, id == 0 ? 0. : 0.35);
        int i = 0;
        for (const auto& n : cloud.GetNodes()) {
            auto p = n->GetPos();
            csv << id << ',' << i++ << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << n->GetMass() << ','
                << n->volume << ',' << n->GetVolumeSize() << ',' << n->is_boundary;
            for (int k = 0; k < 3; k++)
                csv << ',' << m[k]->GetMapOfNodes().count(n.get());
            csv << '\n';
        }
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/peri-fill-layers.csv"
