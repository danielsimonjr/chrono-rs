#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-random-parameters.sh BUILD OUT [WASM]
# Public methods only. No hooks into the per-law random engines.
# cpp.csv: case, seed, index, ChRandom draw, mean, standard deviation,
# shape, scale, average, minimum, continuum x/y/cdfX/cdfY, discrete x/y/cdfY.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/parameters.cpp" <<'CPP'
#include "chrono/core/ChRandom.h"
#include <iomanip>
#include <iostream>

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    struct Settings {
        double seed, mean, deviation, shape, scale, average, minimum;
    };
    Settings cases[] = {
        {0.875, 0., 1., 1., 1., 3.25, 1.},
        {1.75, -1.25, 2.5, 1.75, 3., 2.25, .3},
        {5489.125, 8., .25, .5, 17.5, 1.7, .125},
        {4294967295.75, -32., 1e-5, 12., .01, 1.25e-8, 0.},
    };
    int index = 0;
    for (const auto& c : cases) {
        ChRandom::SetSeed(c.seed);
        ChNormalDistribution normal(c.mean, c.deviation);
        ChWeibullDistribution weibull(c.shape, c.scale);
        ChZhangDistribution zhang(c.average, c.minimum);
        ChVectorDynamic<> x(6), y(6), values(6), weights(6);
        x << -3., -2., -.25, .125, 1.5, 2.;
        y << 0., 2., 0., 0., (index + 1) * 3., 1.;
        values << 4., -3., 2.5, 4., 0., 9.;
        weights << 2., 3., 0., 4., 1., (index + 1) * 2.;
        ChContinuumDistribution density(x, y);
        ChDiscreteDistribution discrete(values, weights);
        x.setZero(); y.setZero(); values.setZero(); weights.setZero();
        for (int i = 0; i < 6; ++i) {
            std::cout << index << ',' << c.seed << ',' << i << ',' << ChRandom::Get()
                      << ',' << normal.GetMean() << ',' << normal.GetSTD()
                      << ',' << weibull.GetShapeParam() << ',' << weibull.GetScaleParam()
                      << ',' << zhang.GetAverageSize() << ',' << zhang.GetMinSize()
                      << ',' << density.GetProbabilityXPoints()(i) << ',' << density.GetProbabilityYPoints()(i)
                      << ',' << density.GetProbabilityCDFCumulativeX()(i) << ',' << density.GetProbabilityCDFCumulativeY()(i)
                      << ',' << discrete.GetProbabilityXPoints()(i) << ',' << discrete.GetProbabilityYPoints()(i)
                      << ',' << discrete.GetProbabilityCDFCumulativeY()(i) << '\n';
        }
        ++index;
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/parameters.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/parameters"
"$out/parameters" > "$out/cpp.csv"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/core_random_parameters.mjs" "$3" "$out/cpp.csv"
fi
