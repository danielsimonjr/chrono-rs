#!/usr/bin/env bash
# Usage: bash ray-cylinder.sh BUILD OUT (shared Chrono_core)
# Runs __intersection__cylinder_intersect of cylinder.cu, compiled for the host with optix-host, on single rays that a
# host::Ray transforms to the unit cylinder as ChOptixGeometry::AddCylinder scales it (radius, radius, height).
# Headerless OUT/ray-cylinder.csv:
#   radius, half height, origin(3), unit direction(3), range, texture coordinates(2), tangent(3) and normal(3) of the unit
#     cylinder; range -1 and zeros for a miss
#   three values: WAVELENGTH_RED, WAVELENGTH_GREEN and WAVELENGTH_BLUE of phys_cam_ops.cu (nm)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ray-cylinder.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source "$(dirname "$0")/optix-build.sh"
tr -d '\r' < "$root/src/chrono_sensor/cuda/phys_cam_ops.cu" | sed -n 's/^#define WAVELENGTH_.*/&/p' > "$tmp/wavelengths.inc"
cat > "$tmp/main.cpp" <<'CPP'
#include "scene.h"
#include "wavelengths.inc"
int main(int, char** argv) {
    FILE* csv = fopen(argv[1], "wb");
    std::mt19937 random(5);
    auto u = [&](double low, double high) { return low + (high - low) * (random() / 4294967296.0); };
    // Higher, as high as and lower than the radius.
    const double sizes[][2] = {{.5, 1}, {.8, .4}, {1, .1}, {2, .05}};
    for (auto [radius, half] : sizes) for (int k = 0; k < 40; k++) {
        // From outside or from inside to a point of the wall or of an end disk, with a distance to the edge; some rays miss.
        const bool inside = k % 4 == 3, miss = k % 10 == 9;
        const double a = u(-3, 3), r = radius * u(.1, .9);
        chrono::ChVector3d goal = k % 2 ? chrono::ChVector3d(radius * cos(a), radius * sin(a), half * u(-.9, .9)) : chrono::ChVector3d(r * cos(a), r * sin(a), k % 4 ? half : -half);
        const double b = a + u(-.6, .6), far = inside ? .3 * radius : 2 * radius + 1;
        chrono::ChVector3d from(far * cos(b), far * sin(b), inside ? half * u(-.5, .5) : k % 2 ? half * u(-3, 3) : goal.z() * u(3, 9));
        chrono::ChVector3d d = (goal - from).GetNormalized();
        if (miss) d = -d;
        if (miss && inside) from += d * (3 * radius + 3 * half);
        host::Ray ray{};
        ray.object_origin = {float(from.x() / radius), float(from.y() / radius), float(from.z() / (2 * half))};
        ray.object_direction = {float(d.x() / radius), float(d.y() / radius), float(d.z() / (2 * half))};
        ray.tmin = 0;
        ray.tmax = 1e3f;
        host::rays.push_back(&ray);
        __intersection__cylinder_intersect();
        host::rays.pop_back();
        float v[8] = {};
        const bool hit = ray.tmax < 1e3f;
        if (hit) memcpy(v, ray.attributes, sizeof v);
        fprintf(csv, "%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", radius, half, from.x(), from.y(), from.z(), d.x(), d.y(), d.z(), hit ? double(ray.tmax) : -1.);
        // Attributes: normal, texture coordinates, tangent.
        for (int i : {3, 4, 5, 6, 7, 0, 1, 2}) fprintf(csv, ",%.17g", double(v[i]));
        fputc('\n', csv);
    }
    fprintf(csv, "%.17g,%.17g,%.17g\n", WAVELENGTH_RED, WAVELENGTH_GREEN, WAVELENGTH_BLUE);
    return fclose(csv);
}
CPP
optix_build "$tmp/main.cpp" "$tmp/main" cylinder.cu
LD_LIBRARY_PATH="$build/lib:$build/bin${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" "$tmp/main" "$out/ray-cylinder.csv"
