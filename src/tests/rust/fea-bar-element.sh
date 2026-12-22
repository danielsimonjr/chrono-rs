#!/usr/bin/env bash
# Usage: bash fea-bar-element.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv is headerless with 17 significant digits. Each row has 108
# fields: area, density, E, rdamping, reference A[3], B[3], position A[3],
# B[3], velocity A[3], B[3], then GetRestLength, GetMass, GetCurrentLength,
# GetStrain, GetStress, GetCurrentForce, internal forces[6], nodal mass
# added to each node, and H for the factors (1, 0, 0) and (0.4, 0.3, 2),
# each 6 x 6 row-major. Rows cover tension, compression, zero speed, pure
# transverse speed, the reference state and a long rotated bar.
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
cat > "$out/bar.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>

// SetupInitial is private; the mesh calls it in a full system.
#define private public
#include "chrono/fea/ChElementBar.h"
#undef private

using namespace chrono;
using namespace chrono::fea;

static void vec(const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); }

int main() {
    std::cout << std::setprecision(17);
    struct Case {
        double area, density, E, r;
        ChVector3d x0[2], x[2], v[2];
    };
    const Case cases[] = {
        {1e-4, 7800, 2e11, 0.01, {{0, 0, 0}, {2, 0, 0}}, {{0, 0, 0}, {2.01, 0, 0}}, {{0, 0, 0}, {0.3, 0, 0}}},
        {1e-4, 7800, 2e11, 0.01, {{0, 0, 0}, {2, 0, 0}}, {{0.1, 0.2, -0.1}, {1.8, 0.5, 0.2}}, {{0.2, -0.1, 0}, {-0.4, 0.5, 0.7}}},
        {3e-3, 1000, 1e7, 0, {{1, 2, 3}, {1, 2, 4.5}}, {{1, 2, 3}, {1, 2, 4.5}}, {{0, 0, 0}, {0, 0, 0}}},
        {3e-3, 1000, 1e7, 0.2, {{1, 2, 3}, {1, 2, 4.5}}, {{1, 2, 3}, {1.2, 2.1, 4.4}}, {{0, 0, 0}, {1, -2, 0}}},
        {0.01 * 0.01, 1000, 0.01e9, 0.01, {{-1, 0, 2}, {2, 1, 1}}, {{-0.5, 0.3, 2.2}, {0.4, 1.2, 0.6}}, {{1, 1, 1}, {0, 2, -1}}},
        {2e-2, 2500, 3e10, 1e-3, {{0, 0, 0}, {30, 40, 0}}, {{0, 0, 0}, {-40.1, 30, 0.5}}, {{0, 0, 0}, {-3, -4, 0}}},
    };
    const double factors[2][3] = {{1, 0, 0}, {0.4, 0.3, 2}};
    for (const auto& c : cases) {
        auto a = std::make_shared<ChNodeFEAxyz>(c.x0[0]);
        auto b = std::make_shared<ChNodeFEAxyz>(c.x0[1]);
        ChElementBar bar;
        bar.SetNodes(a, b);
        bar.SetArea(c.area);
        bar.SetDensity(c.density);
        bar.SetYoungModulus(c.E);
        bar.SetRayleighDamping(c.r);
        bar.SetupInitial(nullptr);
        // ChNodeFEAbase leaves m_TotalMass uninitialized; ChMesh zeroes it
        // before the elements add their shares (ChMesh.cpp:449).
        a->m_TotalMass = 0;
        b->m_TotalMass = 0;
        bar.ComputeNodalMass();
        a->SetPos(c.x[0]);
        b->SetPos(c.x[1]);
        a->SetPosDt(c.v[0]);
        b->SetPosDt(c.v[1]);
        std::cout << c.area << ',' << c.density << ',' << c.E << ',' << c.r;
        for (const auto* g : {c.x0, c.x, c.v})
            for (int i = 0; i < 2; i++)
                vec(g[i]);
        std::cout << ',' << bar.GetRestLength() << ',' << bar.GetMass() << ',' << bar.GetCurrentLength() << ','
                  << bar.GetStrain() << ',' << bar.GetStress() << ',' << bar.GetCurrentForce();
        ChVectorDynamic<> Fi(6);
        bar.ComputeInternalForces(Fi);
        for (int i = 0; i < 6; i++)
            std::cout << ',' << Fi(i);
        std::cout << ',' << a->m_TotalMass << ',' << b->m_TotalMass;
        for (const auto& f : factors) {
            ChMatrixDynamic<> H(6, 6);
            bar.ComputeKRMmatricesGlobal(H, f[0], f[1], f[2]);
            for (int i = 0; i < 6; i++)
                for (int j = 0; j < 6; j++)
                    std::cout << ',' << H(i, j);
        }
        std::cout << '\n';
    }
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/bar.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/bar.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/bar"
"$out/bar" > "$out/cpp.csv"
