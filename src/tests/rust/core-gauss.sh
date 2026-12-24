#!/usr/bin/env bash
# Usage: bash core-gauss.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has 131 headerless rows. Domain (0 triangle, 1 square, 2 cube),
# total points, one-based point number, natural coordinates xyz, weight.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/gauss.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "chrono/fea/ChGaussIntegrationRule.h"

using namespace chrono::fea;

int main() {
    ChGaussIntegrationRule rule;
    std::cout << std::setprecision(17);
    auto sample = [&](int domain, int count, auto method) {
        std::vector<ChGaussPoint*> points;
        (rule.*method)(count, &points);
        if (points.size() != count)
            throw std::runtime_error("Unexpected rule size");
        for (auto point : points) {
            const auto p = point->GetLocalCoordinates();
            std::cout << domain << ',' << count << ',' << point->GetNumber() << ','
                      << p.x() << ',' << p.y() << ',' << p.z() << ',' << point->GetWeight() << '\n';
            // The C++ point destructor leaves the element matrix to its caller.
            delete point->MatrB;
            delete point;
        }
    };
    sample(0, 1, &ChGaussIntegrationRule::SetIntOnTriangle);
    for (int n = 1; n <= 4; ++n)
        sample(1, n * n, &ChGaussIntegrationRule::SetIntOnSquare);
    for (int n = 1; n <= 4; ++n)
        sample(2, n * n * n, &ChGaussIntegrationRule::SetIntOnCube);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/gauss.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/gauss"
"$out/gauss" > "$out/cpp.csv"
