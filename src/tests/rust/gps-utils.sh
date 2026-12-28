#!/usr/bin/env bash
# Usage: bash gps-utils.sh BUILD OUT
# The six coordinate conversions of chrono_sensor/utils/ChGPSUtils.cpp,
# compiled from that file against a shared Chrono_core build (the sensor
# module need not be enabled), on references near the poles, the equator and
# both sides of the antimeridian; the GPS inputs of GPS2Cartesian and GPS2ENU
# lie near each reference or across the antimeridian from it.
# Headerless gps-utils.csv: function (0 Cartesian2GPS, 1 GPS2Cartesian,
# 2 Cartesian2ENU, 3 ENU2Cartesian, 4 ENU2GPS, 5 GPS2ENU), the input x, y, z,
# the reference x, y, z, then the output x, y, z.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/gps-utils.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# ChApiSensor.h comes from the sensor build; an empty export macro stands in.
mkdir -p "$tmp/include/chrono_sensor"
printf '#pragma once\n#define CH_SENSOR_API\n' > "$tmp/include/chrono_sensor/ChApiSensor.h"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include <cmath>
#include <functional>
#include <vector>
#include "chrono_sensor/utils/ChGPSUtils.h"
using namespace chrono;
using namespace chrono::sensor;
int main() {
    std::vector<std::function<void(ChVector3d&, ChVector3d&)>> f = {Cartesian2GPS, GPS2Cartesian, Cartesian2ENU,
                                                                      ENU2Cartesian, ENU2GPS, GPS2ENU};
    std::vector<ChVector3d> refs = {{-89.400, 43.070, 260.0}, {0, 0, 0}, {179.95, -33.5, 12.5}, {-179.99, 10, -3},
                                    {12.5, 89.5, 1000}, {-75.25, -60.125, 0.5}};
    std::vector<ChVector3d> points = {{0, 0, 0},       {100.5, -250.25, 3.5},     {-5000, 12000, -40},
                                      {2.5e5, 1e5, 7}, {-179.97, 43.0701, 261.0}, {179.999, -33.4, 0}};
    // GPS2Cartesian and GPS2ENU take GPS points: offsets from the reference,
    // and two longitudes on either side of the antimeridian.
    std::vector<ChVector3d> offsets = {{0, 0, 0}, {0.01, -0.02, 3}, {-0.3, 0.15, -12}, {1.5, -0.75, 100}};
    std::vector<ChVector3d> crossers = {{-179.97, -33.4, 0}, {179.999, 10.01, -3}};
    // Check each direction independently. A round trip can hide two cancelling origin errors.
    for (auto ref : refs) {
        const auto origin = ref;
        ChVector3d zero(0, 0, 0);
        ENU2GPS(zero, ref);
        if (!((zero - origin).Length() < 1e-10))
            return 1;
        auto point = origin;
        GPS2ENU(point, ref);
        if (!(point.Length() < 1e-7))
            return 2;
        point = origin + ChVector3d(0, 0, 5);
        GPS2ENU(point, ref);
        if (!((point - ChVector3d(0, 0, 5)).Length() < 1e-7))
            return 3;
        const double metres = EARTH_RADIUS * std::acos(-1.0) / 180;
        for (auto axis : {ChVector3d(1, 0, 0), ChVector3d(0, 1, 0)}) {
            point = origin + 0.001 * axis;
            GPS2ENU(point, ref);
            double factor = axis.x() ? std::cos(origin.y() * std::acos(-1.0) / 180) : 1;
            if (!((point - (0.001 * metres * factor) * axis).Length() < 1e-7))
                return 4;
        }
        if ((ref - origin).Length() != 0)
            return 5;
    }
    for (int k = 0; k < 6; ++k)
        for (auto& r : refs) {
            std::vector<ChVector3d> inputs = points;
            if (k == 1 || k == 5) {
                inputs = crossers;
                for (auto& d : offsets)
                    inputs.push_back(r + d);
            }
            for (auto& p : inputs) {
                ChVector3d c = p, ref = r;
                f[k](c, ref);
                std::printf("%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", k, p.x(), p.y(), p.z(), r.x(), r.y(), r.z(),
                            c.x(), c.y(), c.z());
            }
        }
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$tmp/include" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono_sensor/utils/ChGPSUtils.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/gps-utils.csv"
