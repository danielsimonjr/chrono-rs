#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-mesh-surface.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from ChMeshSurface::AddFacesFromNodeSet on a ChMesh of a tetrahedron (nodes 0-3), a
# hexahedron (nodes 5-12), a second tetrahedron (nodes 1-4) and an ANCF shell (xyzD nodes 13-16), in that
# element order. One row per node set, in script order:
#  set, face count, then per face: kind (0 ChTetrahedronFace, 1 ChHexahedronFace, 2 shell element), element
#  index, corner nodes from GetNode (-1 padded to four; none for a shell)
# Sets: 0 {0, 1, 2, 3}, 1 the hexahedron nodes, 2 hexahedron nodes 4-7 {9, 10, 11, 12}, 3 {1, 2, 3, 4, 0}, 4 none.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/surface.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChHexahedronFace.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChMeshSurface.h"
#include "chrono/fea/ChTetrahedronFace.h"

using namespace chrono;
using namespace chrono::fea;

int main() {
    std::cout << std::setprecision(17);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAbase>> nodes;
    std::vector<std::shared_ptr<ChNodeFEAxyz>> xyz;
    for (int i = 0; i < 13; ++i) {
        auto n = chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(0.1 * i, 0.05 * i * i, -0.02 * i));
        xyz.push_back(n);
        nodes.push_back(n);
        mesh->AddNode(n);
    }
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> xyzd;
    for (int i = 0; i < 4; ++i) {
        auto n = chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(i % 2, i / 2, 2.0), ChVector3d(0, 0, 1));
        xyzd.push_back(n);
        nodes.push_back(n);
        mesh->AddNode(n);
    }
    auto tet0 = chrono_types::make_shared<ChElementTetraCorot_4>();
    tet0->SetNodes(xyz[0], xyz[1], xyz[2], xyz[3]);
    auto hex = chrono_types::make_shared<ChElementHexaCorot_8>();
    hex->SetNodes(xyz[5], xyz[6], xyz[7], xyz[8], xyz[9], xyz[10], xyz[11], xyz[12]);
    auto tet1 = chrono_types::make_shared<ChElementTetraCorot_4>();
    tet1->SetNodes(xyz[1], xyz[2], xyz[3], xyz[4]);
    auto shell = chrono_types::make_shared<ChElementShellANCF_3423>();
    shell->SetNodes(xyzd[0], xyzd[1], xyzd[2], xyzd[3]);
    mesh->AddElement(tet0);
    mesh->AddElement(hex);
    mesh->AddElement(tet1);
    mesh->AddElement(shell);
    auto index = [&](std::shared_ptr<ChNodeFEAxyz> n) {
        for (int k = 0; k < (int)nodes.size(); ++k)
            if (nodes[k] == n)
                return k;
        return -2;
    };
    auto element = [&](const std::shared_ptr<ChElementBase>& e) {
        for (unsigned int k = 0; k < mesh->GetNumElements(); ++k)
            if (mesh->GetElement(k) == e)
                return (int)k;
        return -2;
    };
    std::vector<std::vector<int>> sets = {{0, 1, 2, 3}, {5, 6, 7, 8, 9, 10, 11, 12}, {9, 10, 11, 12}, {1, 2, 3, 4, 0}, {}};
    for (size_t s = 0; s < sets.size(); ++s) {
        ChMeshSurface surface(mesh.get());
        std::vector<std::shared_ptr<ChNodeFEAbase>> set;
        for (int k : sets[s])
            set.push_back(nodes[k]);
        surface.AddFacesFromNodeSet(set);
        std::cout << s << ',' << surface.GetFaces().size();
        for (auto& f : surface.GetFaces()) {
            if (auto t = std::dynamic_pointer_cast<ChTetrahedronFace>(f)) {
                int e = -2;
                for (auto el : {std::static_pointer_cast<ChElementBase>(tet0), std::static_pointer_cast<ChElementBase>(tet1)})
                    for (int j = 0; j < 4; ++j) {
                        ChTetrahedronFace probe(std::static_pointer_cast<ChElementTetrahedron>(
                                                    std::dynamic_pointer_cast<ChElementTetraCorot_4>(el)), j);
                        if (probe.GetNode(0) == t->GetNode(0) && probe.GetNode(1) == t->GetNode(1) && probe.GetNode(2) == t->GetNode(2))
                            e = element(el);
                    }
                std::cout << ",0," << e << ',' << index(t->GetNode(0)) << ',' << index(t->GetNode(1)) << ','
                          << index(t->GetNode(2)) << ",-1";
            } else if (auto h = std::dynamic_pointer_cast<ChHexahedronFace>(f)) {
                std::cout << ",1," << element(hex);
                for (unsigned int i = 0; i < 4; ++i)
                    std::cout << ',' << index(h->GetNode(i));
            } else {
                std::cout << ",2," << element(std::dynamic_pointer_cast<ChElementBase>(f)) << ",-1,-1,-1,-1";
            }
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/surface.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/surface"
"$out/surface" > "$out/cpp.csv"
