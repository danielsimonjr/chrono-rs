#!/usr/bin/env bash
# Usage: bash peri-fill.sh BUILD OUT
# Clouds from the real ChPeridynamics::FillBox, FillSphere and Fill. Each CSV
# row is case, node index, position x y z, mass, volume, horizon radius,
# collision radius, volume size and boundary flag. Cases: 0 a rotated box
# whose lengths are not multiples of the spacing; 1 the same box jittered
# by 0.35 after ChRandom::SetSeed(7); 2 a sphere with default factors;
# 3 a sphere whose radius falls between lattice shells; 4 four sampled
# points with total mass and volume.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/peri-fill.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChRandom.h"
#include "chrono_peridynamics/ChPeridynamics.h"
#include "chrono_peridynamics/ChMatterPeriBB.h"
#include <fstream>
#include <iomanip>
using namespace chrono;
using namespace chrono::peridynamics;

static void dump(std::ostream& csv, int id, const ChPeridynamics& cloud) {
    int i = 0;
    for (const auto& n : cloud.GetNodes()) {
        auto p = n->GetPos();
        csv << id << ',' << i++ << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << n->GetMass() << ','
            << n->volume << ',' << n->GetHorizonRadius() << ',' << n->GetCollisionRadius() << ','
            << n->GetVolumeSize() << ',' << n->is_boundary << '\n';
    }
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    ChCoordsys<> frame(ChVector3d(2, -3, 1), QuatFromAngleAxis(0.7, ChVector3d(1, 2, 2).GetNormalized()));
    {
        ChPeridynamics cloud;
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        cloud.AddMatter(m);
        cloud.FillBox(m, ChVector3d(2.25, 1.5, 1.2), 0.5, 800., frame, 2.5, 0.375, 0.);
        dump(csv, 0, cloud);
    }
    {
        ChRandom::SetSeed(7);
        ChPeridynamics cloud;
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        cloud.AddMatter(m);
        cloud.FillBox(m, ChVector3d(2.25, 1.5, 1.2), 0.5, 800., frame, 2.5, 0.375, 0.35);
        dump(csv, 1, cloud);
    }
    {
        ChPeridynamics cloud;
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        cloud.AddMatter(m);
        cloud.FillSphere(m, 1.0, 0.5, 1200.);
        dump(csv, 2, cloud);
    }
    {
        ChPeridynamics cloud;
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        cloud.AddMatter(m);
        cloud.FillSphere(m, 1.3, 0.4, 950., frame, 1.75, 0.25);
        dump(csv, 3, cloud);
    }
    {
        ChPeridynamics cloud;
        auto m = chrono_types::make_shared<ChMatterPeriBB>();
        cloud.AddMatter(m);
        std::vector<ChVector3d> points = {{0, 0, 0}, {0.3, 0, 0}, {0, -0.25, 0.1}, {0.2, 0.2, -0.4}};
        cloud.Fill(m, points, 0.3, 12., 0.024, 1.5, 0.2, frame);
        dump(csv, 4, cloud);
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PERIDYNAMICS \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_peridynamics/"{ChNodePeri,ChMatterPeriBB,ChPeridynamics}.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/peri-fill.csv"
