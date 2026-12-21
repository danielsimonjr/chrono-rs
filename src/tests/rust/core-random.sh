#!/usr/bin/env bash
# Usage: bash core-random.sh BUILD OUT (shared Chrono_core, Linux libstdc++)
# cpp.csv: seed, ordinal, ChRandom::Get, constant, uniform, normal, Weibull,
# Zhang, continuum, discrete, continuum CDF x and y, discrete CDF y.
# Last three fields use the table index ordinal modulo 6.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-random.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChRandom.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;

// Only ChRandom has a public seed setter. Each other stochastic distribution
// owns a private mt19937 initialized from random_device. This fixture uses
// C++17 explicit instantiation ([temp.explicit]) to obtain a member pointer
// for test seeding only. Constructors, CDFs and GetRandom are unmodified
// library code. No assumptions about the memory layout of any class.
template<class Tag, typename Tag::Member member>
struct SeedHook {
    friend typename Tag::Member access(Tag) { return member; }
};

#define TEST_SEED(D) \
    struct D##Tag { \
        using Member = std::mt19937 D::*; \
        friend Member access(D##Tag); \
    }; \
    template struct SeedHook<D##Tag, &D::m_generator>; \
    void seed(D& dist, unsigned value) { (dist.*access(D##Tag{})).seed(value); }
TEST_SEED(ChUniformDistribution)
TEST_SEED(ChNormalDistribution)
TEST_SEED(ChWeibullDistribution)
TEST_SEED(ChZhangDistribution)
TEST_SEED(ChContinuumDistribution)
TEST_SEED(ChDiscreteDistribution)
#undef TEST_SEED

void run(unsigned value) {
    ChRandom::SetSeed(value);
    ChConstantDistribution fixed(-3.5);
    ChUniformDistribution uniform(-2.25, 5.75);
    ChNormalDistribution normal(-1.25, 2.5);
    ChWeibullDistribution weibull(1.75, 3.);
    ChZhangDistribution zhang(3.25, 1.);
    ChVectorDynamic<> x(6), y(6), values(6), weights(6);
    x << -3., -2., -.25, .125, 1.5, 2.;
    y << 0., 2., 0., 0., 4., 1.;
    values << 4., -3., 2.5, 8., 0., 9.;
    weights << 2., 3., 0., 4., 1., 2.;
    ChContinuumDistribution continuum(x, y);
    ChDiscreteDistribution discrete(values, weights);
    seed(uniform, value);
    seed(normal, value);
    seed(weibull, value);
    seed(zhang, value);
    seed(continuum, value);
    seed(discrete, value);

    for (int i = 0; i <= 1024; ++i) {
        double fields[] = {
            ChRandom::Get(), fixed.GetRandom(), uniform.GetRandom(), normal.GetRandom(),
            weibull.GetRandom(), zhang.GetRandom(), continuum.GetRandom(), discrete.GetRandom(),
            continuum.GetProbabilityCDFCumulativeX()(i%6),
            continuum.GetProbabilityCDFCumulativeY()(i%6),
            discrete.GetProbabilityCDFCumulativeY()(i%6)
        };
        // Include pairs of consecutive draws across MT19937 twist boundaries.
        if (i < 10 || i == 30 || i == 31 || (i >= 310 && i <= 313) ||
            (i >= 622 && i <= 625) || i == 1024) {
            std::cout << value << ',' << i;
            for (double f : fields) {
                if (!std::isfinite(f)) throw std::runtime_error("Nonfinite sample");
                std::cout << ',' << f;
            }
            std::cout << '\n';
        }
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (unsigned s : {0u, 5489u, 0x9e3779b9u, 0xffffffffu}) run(s);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
