#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash collision-info.sh /path/to/chrono-build /path/to/output
#
# ChCollisionInfo (src/chrono/collision/ChCollisionInfo.h): the default
# constructor before and after SetDefaultEffectiveCurvatureRadius, the copy
# constructor with and without swap, and SwapModels, with and without a
# reaction cache. Models and shapes are printed as indices (-1 for none).
# One row per case: case, default radius after the case, modelA, modelB,
# shapeA, shapeB, vpA xyz, vpB xyz, vN xyz, distance, eff_radius, has cache,
# then the six cache values (0 without a cache).
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/collision-info.cpp" <<'CPP'
#include "chrono/collision/ChCollisionInfo.h"
#include <iomanip>
#include <iostream>
using namespace chrono;
// Only the addresses are used: models and shapes are identified by index.
alignas(8) char models[3], shapes[3];
ChCollisionModel* model(int i) { return i < 0 ? nullptr : reinterpret_cast<ChCollisionModel*>(&models[i]); }
ChCollisionShape* shape(int i) { return i < 0 ? nullptr : reinterpret_cast<ChCollisionShape*>(&shapes[i]); }
template <class T> int id(T* p, const char* base) { return p ? int(reinterpret_cast<const char*>(p) - base) : -1; }
float cache[6] = {1.5f, -2.25f, 3.125f, 0.1f, -0.2f, 0.3f};
void row(int k, const ChCollisionInfo& c) {
    auto v = [](const ChVector3d& a) { std::cout << ',' << a.x() << ',' << a.y() << ',' << a.z(); };
    std::cout << k << ',' << ChCollisionInfo::GetDefaultEffectiveCurvatureRadius() << ',' << id(c.modelA, models) << ','
              << id(c.modelB, models) << ',' << id(c.shapeA, shapes) << ',' << id(c.shapeB, shapes);
    v(c.vpA); v(c.vpB); v(c.vN);
    std::cout << ',' << c.distance << ',' << c.eff_radius << ',' << (c.reaction_cache != nullptr);
    for (int i = 0; i < 6; ++i)
        std::cout << ',' << (c.reaction_cache ? c.reaction_cache[i] : 0.f);
    std::cout << '\n';
}
ChCollisionInfo filled(int a, int b, int sa, int sb, ChVector3d pa, ChVector3d pb, ChVector3d n, double d, bool cached) {
    ChCollisionInfo c;
    c.modelA = model(a); c.modelB = model(b); c.shapeA = shape(sa); c.shapeB = shape(sb);
    c.vpA = pa; c.vpB = pb; c.vN = n; c.distance = d;
    c.reaction_cache = cached ? cache : nullptr;
    return c;
}
int main() {
    std::cout << std::setprecision(17);
    row(0, ChCollisionInfo());
    ChCollisionInfo::SetDefaultEffectiveCurvatureRadius(0.2);
    row(1, ChCollisionInfo());
    const ChCollisionInfo a = filled(0, 2, 1, -1, {0.1, -0.2, 0.3}, {0.1, -0.2, 0.3 - 1. / 3.}, {0, 0, -1}, -1. / 3., true);
    row(2, a);
    row(3, ChCollisionInfo(a));
    row(4, ChCollisionInfo(a, true));
    ChCollisionInfo b = a;
    b.SwapModels();
    row(5, b);
    ChCollisionInfo::SetDefaultEffectiveCurvatureRadius(0.0125);
    ChCollisionInfo c = filled(1, -1, -1, 2, {1e3, 1e-3, -7}, {-2.5, 0.75, 4}, {0.6, -0.8, 0}, 0.0625, false);
    c.eff_radius = 3.5;
    row(6, c);
    row(7, ChCollisionInfo(c, true));
    c.SwapModels();
    c.SwapModels();
    row(8, c);
    ChCollisionInfo d;
    d.SwapModels();
    row(9, d);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/collision-info.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/collision-info"
"$out/collision-info" > "$out/collision-info.csv"
