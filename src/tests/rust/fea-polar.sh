#!/usr/bin/env bash
# Usage: bash fea-polar.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv is headerless with 17 significant digits. Each row has 30
# fields: entry (0 = ChPolarDecomposition<>::Compute, 1 = the wrapped
# PolarDecomposition::Compute), tolerance, M[9], Q[9], S[9] row-major, and the
# returned determinant. Every matrix is decomposed three times: through the
# wrapper with tolerance 1e-12 (the wrapper ignores it), and through the
# wrapped class with 1e-6 and 1e-12. Singular matrices print a warning on
# stdout, which this generator discards.
set -euo pipefail
if (( $# != 2 )); then
    echo "usage: $0 BUILD OUT" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
cat > "$out/polar.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <vector>

#include "chrono/fea/ChPolarDecomposition.h"

using namespace chrono;
using namespace chrono::fea;

static ChMatrix33<> Rotation(double angle, ChVector3d axis) {
    return ChMatrix33<>(angle, axis.GetNormalized());
}

int main() {
    std::ostringstream csv;
    csv << std::setprecision(17);
    std::vector<ChMatrix33<>> cases;
    ChMatrix33<> m;
    m << 1, 2, 0.5, -0.3, 1.5, 0.2, 0.4, -0.7, 2;  // general, not symmetric
    cases.push_back(m);
    cases.push_back(ChMatrix33<>(1));  // identity
    cases.push_back(Rotation(1.1, {1, -2, 0.5}));  // pure rotation
    ChMatrix33<> u;
    u << 2, 0.1, 0, 0.1, 1, 0.2, 0, 0.2, 0.5;
    cases.push_back(Rotation(CH_PI - 1e-7, {0.3, 0.4, -0.2}) * u);  // rotation near pi
    cases.push_back(Rotation(CH_PI, {0, 0, 1}) * u);                 // rotation by pi
    ChMatrix33<> d;
    d << 1e-3, 0, 0, 0, 1, 0, 0, 0, 1e3;
    cases.push_back(Rotation(0.7, {1, 1, 1}) * d * Rotation(-0.2, {0, 1, 0}));  // wide stretch range
    ChMatrix33<> r;
    r << -1, 0, 0, 0, 1, 0, 0, 0, 1;
    cases.push_back(Rotation(0.4, {0, 1, 1}) * r * u);  // reflection
    m << -2, 0.3, 0.1, 0.5, -1, 0.2, 0.1, 0.4, -3;     // negative determinant
    cases.push_back(m);
    m << 1, 0, 0, 0, 1, 0, 0, 0, 1e-9;  // nearly singular
    cases.push_back(m);
    m << 1e6, 2e5, 0, -3e5, 2e6, 1e4, 0, 0, 5e5;  // large entries
    cases.push_back(m);
    m << 1e-6, 2e-7, 0, -3e-7, 2e-6, 1e-8, 0, 0, 5e-7;  // small entries
    cases.push_back(m);
    cases.push_back(ChMatrix33<>(0));  // rank 0
    m << 1, 2, 3, 2, 4, 6, -1, -2, -3;  // rank 1
    cases.push_back(m);
    m << 1, 2, 3, 2, 4, 6, 0, 1, 0;  // rank 2
    cases.push_back(m);
    m << 1, 0.5, 0, 0, 1, 0.5, 0.2, 0, 1;  // shear
    cases.push_back(m);
    auto print = [&](int entry, double tol, const ChMatrix33<>& M, const ChMatrix33<>& Q, const ChMatrix33<>& S,
                     double det) {
        csv << entry << ',' << tol;
        for (const auto* A : {&M, &Q, &S})
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    csv << ',' << (*A)(i, j);
        csv << ',' << det << '\n';
    };
    for (const auto& M : cases) {
        ChMatrix33<> Q, S;
        double det = ChPolarDecomposition<>::Compute(M, Q, S, 1e-12);
        print(0, 1e-12, M, Q, S, det);
        for (double tol : {1e-6, 1e-12}) {
            det = PolarDecomposition::Compute(M.data(), Q.data(), S.data(), tol);
            print(1, tol, M, Q, S, det);
        }
    }
    std::cerr << csv.str();
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/polar.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/polar.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/polar"
"$out/polar" 2> "$out/cpp.csv" > /dev/null
