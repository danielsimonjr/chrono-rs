#!/usr/bin/env bash
# Usage: bash fea-tetra10-corot.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv is headerless with 17 significant digits. The first field is
# the record kind, the second the case:
#   0 setup: E, nu, density, alpha, beta, reference[10][3], GetVolume,
#            StiffnessMatrix[30][30], shape functions N at (0.2, 0.3, 0.1),
#            ComputeNF Qi[30] of F = (1, -2, 3) there and its detJ
#   1 state: state, positions[10][3], velocities[10][3], rotation A[3][3],
#            internal forces[30], H(0.5, 0.3, 2)[30][30], strain[6] and
#            stress[6] at the first Gauss point and at node 5
# Case 0: straight unit tetrahedron, no damping. Case 1: curved, skewed,
# Rayleigh alpha 0.1 and beta 0.01. Case 2: nu = 0, alpha 2. States: at
# rest, rotated with deformation and velocities, near a half turn, and
# inverted corners (ChPolarDecomposition returns a negative determinant and
# UpdateRotation flips A). Matrices are row-major.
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
cat > "$out/tetra10.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

// The stiffness matrix and the B matrices are protected; Update is public.
#define private public
#define protected public
#include "chrono/fea/ChElementTetraCorot_10.h"
#undef protected
#undef private

using namespace chrono;
using namespace chrono::fea;

static std::ostream& out = std::cout;
static void vec(const ChVector3d& p) { out << ',' << p.x() << ',' << p.y() << ',' << p.z(); }

int main() {
    out << std::setprecision(17);
    struct Mat {
        double E, nu, rho, alpha, beta;
    };
    const Mat mats[3] = {{100, 0.25, 1000, 0, 0}, {2e9, 0.3, 7800, 0.1, 0.01}, {5e6, 0, 900, 2, 0}};
    std::vector<std::vector<ChVector3d>> refs(3);
    ChVector3d c[3][4] = {{{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}},
                          {{0.1, -0.2, 0.05}, {1.3, 0.1, -0.1}, {0.2, 0.9, 0.15}, {0.35, 0.25, 1.1}},
                          {{1, 1, 1}, {1.5, 1, 1}, {1, 1.5, 1}, {1, 1, 1.5}}};
    const int edges[6][2] = {{0, 1}, {1, 2}, {0, 2}, {0, 3}, {1, 3}, {2, 3}};
    for (int k = 0; k < 3; k++) {
        for (int i = 0; i < 4; i++)
            refs[k].push_back(c[k][i]);
        for (int e = 0; e < 6; e++) {
            ChVector3d m = (c[k][edges[e][0]] + c[k][edges[e][1]]) * 0.5;
            if (k == 1)
                m += ChVector3d(0.02 * (e % 3 - 1), -0.015 * (e % 2), 0.01 * (e - 2.5) / 2.5);
            refs[k].push_back(m);
        }
    }
    for (int k = 0; k < 3; k++) {
        std::shared_ptr<ChNodeFEAxyz> n[10];
        for (int i = 0; i < 10; i++)
            n[i] = std::make_shared<ChNodeFEAxyz>(refs[k][i]);
        ChElementTetraCorot_10 el;
        el.SetNodes(n[0], n[1], n[2], n[3], n[4], n[5], n[6], n[7], n[8], n[9]);
        auto mat = std::make_shared<ChContinuumElastic>();
        mat->SetYoungModulus(mats[k].E);
        mat->SetPoissonRatio(mats[k].nu);
        mat->SetDensity(mats[k].rho);
        mat->SetRayleighDampingAlpha(mats[k].alpha);
        mat->SetRayleighDampingBeta(mats[k].beta);
        el.SetMaterial(mat);
        el.SetupInitial(nullptr);
        el.UpdateRotation();

        out << 0 << ',' << k << ',' << mats[k].E << ',' << mats[k].nu << ',' << mats[k].rho << ',' << mats[k].alpha
            << ',' << mats[k].beta;
        for (int i = 0; i < 10; i++)
            vec(refs[k][i]);
        out << ',' << el.GetVolume();
        for (int i = 0; i < 30; i++)
            for (int j = 0; j < 30; j++)
                out << ',' << el.StiffnessMatrix(i, j);
        ChElementTetraCorot_10::ShapeVector N;
        el.ShapeFunctions(N, 0.2, 0.3, 0.1);
        for (int i = 0; i < 10; i++)
            out << ',' << N(i);
        ChVectorDynamic<> F(3), Q(30);
        F << 1, -2, 3;
        double detJ;
        el.ComputeNF(0.2, 0.3, 0.1, Q, detJ, F, nullptr, nullptr);
        for (int i = 0; i < 30; i++)
            out << ',' << Q(i);
        out << ',' << detJ << '\n';

        ChVector3d centre = (refs[k][0] + refs[k][1] + refs[k][2] + refs[k][3]) * 0.25;
        for (int s = 0; s < 4; s++) {
            ChMatrix33<> R(1);
            ChVector3d shift(0), spin(0);
            double stretch = 0;
            if (s == 1) {
                R = ChMatrix33<>(CH_PI / 3, ChVector3d(1, 1, 0).GetNormalized());
                shift = ChVector3d(0.3, -0.1, 0.2);
                spin = ChVector3d(0.5, -1, 2);
                stretch = 0.01;
            } else if (s == 2) {
                R = ChMatrix33<>(CH_PI - 0.05, ChVector3d(0.2, -0.5, 1).GetNormalized());
                stretch = -0.02;
                spin = ChVector3d(0, 0, -3);
            } else if (s == 3) {
                R << -1, 0, 0, 0, 1, 0, 0, 0, 1;  // mirror: inverted element
                stretch = 0.005;
            }
            ChVector3d p[10], v[10];
            for (int i = 0; i < 10; i++) {
                ChVector3d d = refs[k][i] - centre;
                ChVector3d def(d.x() * (1 + stretch), d.y() + 0.5 * stretch * d.z(), d.z() - stretch * d.x() * d.y());
                p[i] = centre + shift + R * def;
                v[i] = Vcross(spin, p[i] - centre) + ChVector3d(0.1 * i, -0.05 * i, 0.02);
                n[i]->SetPos(p[i]);
                n[i]->SetPosDt(v[i]);
            }
            el.Update();
            out << 1 << ',' << k << ',' << s;
            for (int i = 0; i < 10; i++)
                vec(p[i]);
            for (int i = 0; i < 10; i++)
                vec(v[i]);
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    out << ',' << el.A(i, j);
            ChVectorDynamic<> Fi(30);
            el.ComputeInternalForces(Fi);
            for (int i = 0; i < 30; i++)
                out << ',' << Fi(i);
            ChMatrixDynamic<> H(30, 30);
            el.ComputeKRMmatricesGlobal(H, 0.5, 0.3, 2);
            for (int i = 0; i < 30; i++)
                for (int j = 0; j < 30; j++)
                    out << ',' << H(i, j);
            for (auto z : {std::vector<double>{0.58541020, 0.1381966, 0.1381966, 0.1381966},
                           std::vector<double>{0, 0.5, 0.5, 0}}) {
                ChStrainTensor<> e = el.GetStrain(z[0], z[1], z[2], z[3]);
                ChStressTensor<> t = el.GetStress(z[0], z[1], z[2], z[3]);
                for (int i = 0; i < 6; i++)
                    out << ',' << e(i);
                for (int i = 0; i < 6; i++)
                    out << ',' << t(i);
            }
            out << '\n';
        }
    }
}
CPP
# The Eigen object layout must match the library build, so pass its architecture flag.
# GEN_ARCH_FLAGS overrides the flags read from the build files.
march=$(grep -m1 -o -e '-march=[^ ]*' "$build/build.ninja" || true)
read -r -a arch <<< "${GEN_ARCH_FLAGS-$march -D_ENABLE_EXTENDED_ALIGNED_STORAGE}"
flags=(-std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE "${arch[@]}" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml")
if [[ ${GEN_SYNTAX_ONLY:-0} == 1 ]]; then
    "${CXX:-$compiler}" "${flags[@]}" -fsyntax-only "$out/tetra10.cpp"
    exit 0
fi
"${CXX:-$compiler}" "${flags[@]}" "$out/tetra10.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/tetra10"
"$out/tetra10" > "$out/cpp.csv"
