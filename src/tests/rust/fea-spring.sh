#!/usr/bin/env bash
# Usage: bash fea-spring.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv is headerless with 17 significant digits. Each row has 144 fields:
# k, r, reference positions[2][3], positions[2][3], velocities[2][3],
# current force, internal forces[2][3], then three matrices, each
# preceded by its factors: kfactor, rfactor, mfactor, H[6][6] row-major.
# Rows 1 to 5 are finite. The last row reuses one reference point for both
# nodes (L_ref = 0): its fields are k, r, then 1 when ComputeKRMmatricesGlobal
# gave only finite values and 0 otherwise.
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
cat > "$out/spring.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>

#include "chrono/fea/ChElementSpring.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    struct Case {
        double k, r;
        ChVector3d x0[2], x[2], v[2];
    };
    const Case cases[] = {
        {30., .5, {{0, 0, 0}, {2, 0, 0}}, {{0, 0, 0}, {2.5, 0, 0}}, {{0, 0, 0}, {.4, 1, 0}}},
        {30., .5, {{0, 0, 0}, {2, 0, 0}}, {{.1, .2, -.3}, {1.1, 1.4, 1.2}}, {{.2, -.1, 0}, {-.3, .5, .7}}},
        {7.5, 0., {{1, 2, 3}, {1, 2, 4.5}}, {{1, 2, 3}, {1, 2, 4.5}}, {{0, 0, 0}, {0, 0, 0}}},
        {1., .01, {{-1, 0, 2}, {2, 1, 1}}, {{-.5, .3, 2.2}, {0.4, 1.2, .6}}, {{1, 1, 1}, {0, 2, -1}}},
        {200., 3., {{0, 0, 0}, {0, 3, 0}}, {{0, 0, 0}, {-0.5, 2.0, 0.9}}, {{0.3, 0, 0}, {-0.2, 0.1, 0.4}}},
    };
    const double factors[][3] = {{1., 0., 0.}, {0.5, 0.25, 0.}, {1., 1., 1.}};
    auto vec = [](const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
    for (const auto& c : cases) {
        auto a = std::make_shared<ChNodeFEAxyz>(c.x0[0]);
        auto b = std::make_shared<ChNodeFEAxyz>(c.x0[1]);
        ChElementSpring spring;
        spring.SetNodes(a, b);
        spring.SetSpringCoefficient(c.k);
        spring.SetDampingCoefficient(c.r);
        a->SetPos(c.x[0]);
        b->SetPos(c.x[1]);
        a->SetPosDt(c.v[0]);
        b->SetPosDt(c.v[1]);
        ChVectorDynamic<> force(6);
        spring.ComputeInternalForces(force);
        std::cout << c.k << ',' << c.r;
        for (const auto& p : c.x0)
            vec(p);
        for (const auto& p : c.x)
            vec(p);
        for (const auto& p : c.v)
            vec(p);
        std::cout << ',' << spring.GetCurrentForce();
        for (int i = 0; i < 6; ++i)
            std::cout << ',' << force(i);
        for (const auto& f : factors) {
            ChMatrixDynamic<> H(6, 6);
            spring.ComputeKRMmatricesGlobal(H, f[0], f[1], f[2]);
            std::cout << ',' << f[0] << ',' << f[1] << ',' << f[2];
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    std::cout << ',' << H(i, j);
        }
        std::cout << '\n';
    }
    {
        auto a = std::make_shared<ChNodeFEAxyz>(ChVector3d(1, 1, 1));
        auto b = std::make_shared<ChNodeFEAxyz>(ChVector3d(1, 1, 1));
        ChElementSpring spring;
        spring.SetNodes(a, b);
        spring.SetSpringCoefficient(4.);
        spring.SetDampingCoefficient(0.1);
        b->SetPos(ChVector3d(1.5, 1, 1));
        ChMatrixDynamic<> H(6, 6);
        spring.ComputeKRMmatricesGlobal(H, 1., 0., 0.);
        std::cout << 4. << ',' << 0.1 << ',' << (H.allFinite() ? 1 : 0) << '\n';
    }
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/spring.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/spring.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/spring"
"$out/spring" > "$out/cpp.csv"
