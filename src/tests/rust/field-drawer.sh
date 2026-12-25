#!/usr/bin/env bash
# Usage: bash src/tests/rust/field-drawer.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, 17 significant digits: the triangle mesh that
# ChVisualModelMesh::Update of chrono/fea/multiphysics/ChDrawer.h builds
# through ChElementDrawerDispatcher, ChDrawerTetrahedron_4 and
# ChDrawerHexahedron_8 (with ChDrawer::AutoComputeNormals) on a
# ChFEModelDeformation. Nodes 0 to 3 are a tetrahedron at (0, 0, 0),
# (0, 1, 0), (1, 0, 0), (0, 0, 1); nodes 4 to 11 the corners of the cube
# [1, 2]³ in hexahedron order. The position of node k in the field is its
# reference plus (k/50, −k/100, k/200) and its speed (k, 1, −k).
# Case 1: the tetrahedron alone, reference positions. Case 2: the
# hexahedron alone, reference positions. Case 3: both elements,
# AddPositionExtractor(ExtractPos()), SetShrinkElements(true, 0.75), the
# scalar property ExtractPos().Length() and the vector property
# ExtractPosDt(). Case 4: as case 3 on a hexahedron with nodes 4 and 5 at
# the same place, so that two triangles have no area.
# Rows, each starting with the case:
#  0, case, vertices, triangles, normals (the buffer sizes)
#  1, case, node count of each element in the order of the mesh
#  2, case, the vertex index triples
#  3, case, the normal index triples
#  4, case, the vertex positions
#  5, case, the normals
#  6, case, the scalar property per vertex (case 3 and 4)
#  7, case, the vector property per vertex (case 3 and 4)
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/drawer.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/fea/multiphysics/ChDrawer.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"

using namespace chrono;
using namespace chrono::fea;
using Node = std::shared_ptr<ChNodeFEAfieldXYZ>;

// The mesh with its protected Update made public.
struct Mesh : ChVisualModelMesh {
    using ChVisualModelMesh::ChVisualModelMesh;
    using ChVisualModelMesh::Update;
};

template <class V>
void Row(int tag, int c, const std::vector<V>& v) {
    std::cout << tag << ',' << c;
    for (auto& x : v)
        std::cout << ',' << x.x() << ',' << x.y() << ',' << x.z();
    std::cout << '\n';
}

void Run(int c, bool tetra, bool hexa, bool extract, bool coincident) {
    std::vector<ChVector3d> at = {{0, 0, 0}, {0, 1, 0}, {1, 0, 0}, {0, 0, 1}, {1, 1, 1}, {2, 1, 1},
                                  {2, 2, 1}, {1, 2, 1}, {1, 1, 2}, {2, 1, 2}, {2, 2, 2}, {1, 2, 2}};
    if (coincident)
        at[5] = at[4];
    std::vector<Node> nodes;
    for (auto& p : at)
        nodes.push_back(chrono_types::make_shared<ChNodeFEAfieldXYZ>(p));
    auto field = chrono_types::make_shared<ChFieldDisplacement3D>();
    for (int k = 0; k < 12; ++k) {
        field->AddNode(nodes[k]);
        auto d = dynamic_cast<ChFieldDataPos3D*>(field->GetNodeDataPointer(nodes[k]));
        d->SetPos(at[k] + ChVector3d(k / 50.0, -k / 100.0, k / 200.0));
        d->SetPosDt(ChVector3d(k, 1, -k));
    }
    auto model = chrono_types::make_shared<ChFEModelDeformation>(field);
    if (tetra) {
        auto a = chrono_types::make_shared<ChFieldElementTetrahedron4>();
        a->SetNodes(nodes[0], nodes[1], nodes[2], nodes[3]);
        model->AddElement(a);
    }
    if (hexa) {
        auto b = chrono_types::make_shared<ChFieldElementHexahedron8>();
        b->SetNodes({nodes[4], nodes[5], nodes[6], nodes[7], nodes[8], nodes[9], nodes[10], nodes[11]});
        model->AddElement(b);
    }
    model->SetupInitial();
    Mesh mesh(model);
    if (extract) {
        mesh.AddPositionExtractor(ExtractPos());
        mesh.SetShrinkElements(true, 0.75);
        mesh.AddPropertyExtractor(ExtractPos().Length(), 0, 1, "len");
        mesh.AddPropertyExtractor(ExtractPosDt(), 0, 1, "speed");
    }
    mesh.Update(nullptr, ChFrame<>());
    auto m = mesh.GetMesh();
    std::cout << 0 << ',' << c << ',' << m->GetCoordsVertices().size() << ',' << m->GetIndicesVertices().size() << ','
              << m->GetCoordsNormals().size() << '\n';
    std::cout << 1 << ',' << c;
    for (auto it = model->CreateIteratorOnElements(); !it->is_end(); it->next())
        std::cout << ',' << it->get_element()->GetNumNodes();
    std::cout << '\n';
    Row(2, c, m->GetIndicesVertices());
    Row(3, c, m->GetIndicesNormals());
    Row(4, c, m->GetCoordsVertices());
    Row(5, c, m->GetCoordsNormals());
    if (extract) {
        auto props = m->GetPropertiesPerVertex();
        std::cout << 6 << ',' << c;
        for (double x : dynamic_cast<ChPropertyScalar*>(props[0])->data)
            std::cout << ',' << x;
        std::cout << '\n';
        Row(7, c, dynamic_cast<ChPropertyVector*>(props[1])->data);
    }
}

int main() {
    // The colormap of the ChVisualModelMesh constructor reads its table
    // from the data folder.
    SetChronoDataPath(CHRONO_DATA);
    std::cout << std::setprecision(17);
    Run(1, true, false, false, false);
    Run(2, false, true, false, false);
    Run(3, true, true, true, false);
    Run(4, false, true, true, true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" -DCHRONO_DATA="\"$root/data/\"" "$out/drawer.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/drawer"
"$out/drawer" > "$out/cpp.csv"
