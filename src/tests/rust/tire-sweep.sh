#!/usr/bin/env bash
# Usage: bash tire-sweep.sh BUILD OUT
# Direct ChTire::DiscTerrainCollision on a ramp, plateau and drop to flat ground.
# Also check the last envelope offset at a narrow lip. edge.csv has center X, radius, hit, depth, friction.
# Headerless cpp.csv columns: method,center XYZ,unit axle XYZ,radius,width,
# hit,depth,friction,contact XYZ,terrain normal XYZ and forward XYZ.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-sweep.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"

using namespace chrono;
using namespace chrono::vehicle;

class Road : public ChTerrain {
    bool patch(double x) const { return x >= -.5 && x <= .5; }
  public:
    double GetHeight(const ChVector3d& p) const override {
        if (!patch(p.x())) return 0;
        return p.x() < 0 ? (p.x() + .5) / 4 : .125;
    }
    ChVector3d GetPoint(const ChVector3d& p) const override {
        return {p.x(), p.y(), GetHeight(p)};
    }
    ChVector3d GetNormal(const ChVector3d& p) const override {
        return patch(p.x()) && p.x() < 0 ? Vnorm(ChVector3d(-.25,0,1)) : VECT_Z;
    }
    float GetCoefficientFriction(const ChVector3d& p) const override {
        return patch(p.x()) ? .375f : .75f;
    }
};

// Only the final diameter sample reaches this raised lip. For .221 the
// rounded x coordinate at i=100 exceeds r, while .25 ends exactly on r.
class Lip : public ChTerrain {
  public:
    double GetHeight(const ChVector3d& p) const override {
        return std::abs(p.x() - .221) <= .0005 ? .22 : -1.;
    }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),GetHeight(p)}; }
    ChVector3d GetNormal(const ChVector3d&) const override { return VECT_Z; }
    float GetCoefficientFriction(const ChVector3d&) const override { return .8f; }
};

int main(int, char** argv) {
    Lip lip;
    std::ofstream edge(argv[1]);
    edge << std::setprecision(17);
    for (double r : {.221, .25}) {
        ChFunctionInterp lookup;
        ChTire::ConstructAreaDepthTable(r, lookup);
        ChCoordsys<> contact;
        double depth;
        float mu;
        ChVector3d center(.221-r,0,.21);
        bool hit = ChTire::DiscTerrainCollision(ChTire::CollisionType::ENVELOPE,
            lip, center, VECT_Y, r, .1, lookup, contact, depth, mu);
        edge << center.x() << ',' << r << ',' << hit << ',' << (hit ? depth : 0.)
             << ',' << (hit ? mu : 0.) << '\n';
    }
    Road road;
    constexpr double radius = .5, width = .25;
    ChFunctionInterp table;
    ChTire::ConstructAreaDepthTable(radius, table);
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    std::cout << std::setprecision(17);
    for (int method = 0; method < 3; ++method) {
        for (auto axle : {ChVector3d(0,1,0), ChVector3d(-.6,.8,0), ChVector3d(0,.96,.28)}) {
            for (int i = -24; i <= 32; ++i) {
                ChVector3d center((i+.25)/32, 0, .53125);
                ChCoordsys<> contact;
                double depth;
                float mu;
                bool hit = ChTire::DiscTerrainCollision(static_cast<ChTire::CollisionType>(method),
                    road, center, axle, radius, width, table, contact, depth, mu);
                std::cout << method;
                vec(center);
                vec(axle);
                std::cout << ',' << radius << ',' << width << ',' << hit;
                if (hit) {
                    std::cout << ',' << depth << ',' << mu;
                    vec(contact.pos);
                    // A cambered one-point query builds a nonorthonormal matrix.
                    // Compare physical orthonormal directions for this case.
                    auto normal = road.GetNormal(contact.pos);
                    vec(method == 0 ? normal : contact.rot.Rotate(VECT_Z));
                    vec(method == 0 ? Vnorm(Vcross(axle, normal)) : contact.rot.Rotate(VECT_X));
                } else {
                    std::cout << ",0,0";
                    vec(VNULL);
                    vec(VNULL);
                    vec(VNULL);
                }
                std::cout << '\n';
            }
        }
    }
}
CPP
# Link only the original vehicle functions used here, even on a core-only build.
vehicle="$root/src/chrono_vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$vehicle/wheeled_vehicle/ChTire.cpp" "$vehicle/ChTerrain.cpp" "$vehicle/ChWorldFrame.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/edge.csv" > "$out/cpp.csv"
