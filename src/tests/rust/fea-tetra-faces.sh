#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-tetra-faces.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from ChTetrahedronFace on the four faces of a ChElementTetraCorot_4 of
# ChNodeFEAxyz nodes with state offsets (node 2 fixed). Rows:
#  -1, node, position (3), speed (3), position offset, speed offset, fixed
#  face, 0, GetNode of the three face nodes (as element node indices), ShapeFunctions at (0.2, 0.3)
#  face, 1, loadable pos and vel coords, field coords, sub blocks, offset, size and active of three
#     blocks, variables, pos block at offset 1 of a zero x (22), vel block at offset 1 of a zero w (19),
#     state increment at offsets 1 and 2 (22) with dv(i) = 0.02 (i + 1) (-1)^(i + 1)
#  face, 2 + k, Qi (9) of ComputeNF at (U, V) = (0.2, 0.3), (0.6, 0.1), (-0.1, 0.5) with
#     F(i) = 1.25 (i + 1) - 3.5 + k, det J, ComputeNormal, IsTriangleIntegrationNeeded
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/faces.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChTetrahedronFace.h"

using namespace chrono;
using namespace chrono::fea;

static bool first = true;
void N(double x) {
    std::cout << (first ? "" : ",") << x;
    first = false;
}
void End() {
    std::cout << '\n';
    first = true;
}
void V(const ChVector3d& v) {
    N(v.x());
    N(v.y());
    N(v.z());
}
template <class T>
void Vec(const T& v) {
    for (int i = 0; i < v.size(); ++i)
        N(v(i));
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d pos[4] = {{0.1, 0.0, -0.2}, {1.3, 0.2, 0.1}, {0.2, 1.1, 0.3}, {0.4, 0.3, 1.2}};
    const ChVector3d vel[4] = {{0.5, -0.1, 0.2}, {-0.3, 0.4, 0.1}, {0.2, 0.2, -0.6}, {0.1, -0.5, 0.3}};
    const unsigned int ox[4] = {2, 9, 13, 18}, ow[4] = {1, 6, 10, 15};
    std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
    for (int i = 0; i < 4; ++i) {
        auto n = chrono_types::make_shared<ChNodeFEAxyz>(pos[i]);
        n->SetPosDt(vel[i]);
        n->NodeSetOffsetPosLevel(ox[i]);
        n->NodeSetOffsetVelLevel(ow[i]);
        n->SetFixed(i == 2);
        nodes.push_back(n);
        N(-1);
        N(i);
        V(pos[i]);
        V(vel[i]);
        N(ox[i]);
        N(ow[i]);
        N(i == 2);
        End();
    }
    auto tet = chrono_types::make_shared<ChElementTetraCorot_4>();
    tet->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
    for (int f = 0; f < 4; ++f) {
        ChTetrahedronFace face(tet, (char)f);
        N(f);
        N(0);
        for (unsigned int i = 0; i < 3; ++i)
            for (int k = 0; k < 4; ++k)
                if (face.GetNode(i) == nodes[k])
                    N(k);
        ChVectorN<double, 3> sf;
        face.ShapeFunctions(sf, 0.2, 0.3);
        Vec(sf);
        End();
        N(f);
        N(1);
        N(face.GetLoadableNumCoordsPosLevel());
        N(face.GetLoadableNumCoordsVelLevel());
        N(face.GetNumFieldCoords());
        N(face.GetNumSubBlocks());
        for (unsigned int b = 0; b < 3; ++b) {
            N(face.GetSubBlockOffset(b));
            N(face.GetSubBlockSize(b));
            N(face.IsSubBlockActive(b));
        }
        std::vector<ChVariables*> vars;
        face.LoadableGetVariables(vars);
        N(vars.size());
        ChState x(22, nullptr);
        x.setZero(x.size(), nullptr);
        face.LoadableGetStateBlockPosLevel(1, x);
        Vec(x);
        ChStateDelta w(19, nullptr);
        w.setZero(w.size(), nullptr);
        face.LoadableGetStateBlockVelLevel(1, w);
        Vec(w);
        ChStateDelta dv(20, nullptr);
        for (int i = 0; i < 20; ++i)
            dv(i) = 0.02 * (i + 1) * (i % 2 ? 1 : -1);
        ChState xn(22, nullptr);
        xn.setZero(xn.size(), nullptr);
        face.LoadableStateIncrement(1, xn, x, 2, dv);
        Vec(xn);
        End();
        const double uv[3][2] = {{0.2, 0.3}, {0.6, 0.1}, {-0.1, 0.5}};
        for (int k = 0; k < 3; ++k) {
            ChVectorDynamic<> F(3);
            for (int i = 0; i < 3; ++i)
                F(i) = 1.25 * (i + 1) - 3.5 + k;
            ChVectorDynamic<> Qi(9);
            Qi.setZero();
            double detJ = 0;
            face.ComputeNF(uv[k][0], uv[k][1], Qi, detJ, F, nullptr, nullptr);
            N(f);
            N(2 + k);
            Vec(Qi);
            N(detJ);
            V(face.ComputeNormal(uv[k][0], uv[k][1]));
            N(face.IsTriangleIntegrationNeeded());
            End();
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/faces.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/faces"
"$out/faces" > "$out/cpp.csv"
