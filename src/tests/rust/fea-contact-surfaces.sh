#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-contact-surfaces.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv from ChContactSurfaceSegmentSet::AddAllSegments, ChContactSurfaceNodeCloud::AddNode,
# AddAllNodes and AddNodesFromNodeSet with DisableSelfCollisions, and ChContactSurfaceMesh::ConstructFromTrimesh
# (twice) with OutputSimpleMesh. Rows by their first value:
#  0, mesh node, rotation flag, position, speed
#  1, segment, rotation flag, node A, node B, owns A, owns B, sweep radius; then 1, -1, count, AABB min, max
#  2, cloud node, rotation flag, node, radius, family group, family mask; then 2, -1, xyz count, rot count, AABB
#  3, face, nodes (3), owns node (3), owns edge (3), wing nodes (3), sweep radius, family group;
#     then 3, -1, triangles, vertices, AABB
#  4, vertex of OutputSimpleMesh, position, speed; 5, face of OutputSimpleMesh, vertices (3), owns node, owns edge
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/surfaces.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/collision/ChCollisionShapeConnectedTriangle.h"
#include "chrono/collision/ChCollisionShapePoint.h"
#include "chrono/collision/ChCollisionShapeSegment.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChContactSurfaceSegmentSet.h"
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"

using namespace chrono;
using namespace chrono::fea;

void N(double x) { std::cout << ',' << x; }
void V(const ChVector3d& v) { N(v.x()); N(v.y()); N(v.z()); }
void Box(const ChAABB& b) { V(b.min); V(b.max); }

int main() {
    std::cout << std::setprecision(17);
    auto mesh = chrono_types::make_shared<ChMesh>();
    std::map<const void*, int> id;
    auto add = [&](std::shared_ptr<ChNodeFEAbase> n) {
        id[n.get()] = mesh->GetNumNodes();
        mesh->AddNode(n);
    };
    std::vector<std::shared_ptr<ChNodeFEAxyz>> xyz;
    for (auto p : {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(1, 1, 0)}) {
        xyz.push_back(chrono_types::make_shared<ChNodeFEAxyz>(p));
        xyz.back()->SetPosDt(p * 0.5 + ChVector3d(0, 0, 1));
        add(xyz.back());
    }
    std::vector<std::shared_ptr<ChNodeFEAxyzD>> cable;
    for (auto p : {ChVector3d(0, 0, 1), ChVector3d(1, 0, 1.2), ChVector3d(2, 0.5, 1.1)}) {
        cable.push_back(chrono_types::make_shared<ChNodeFEAxyzD>(p, ChVector3d(1, 0, 0)));
        add(cable.back());
    }
    std::vector<std::shared_ptr<ChNodeFEAxyzDD>> dd;
    for (auto p : {ChVector3d(0, 2, 0), ChVector3d(2, 2, 0), ChVector3d(1, 2.1, 0.2)}) {
        dd.push_back(chrono_types::make_shared<ChNodeFEAxyzDD>(p, ChVector3d(1, 0, 0), ChVector3d(0, 1, 0)));
        add(dd.back());
    }
    std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> ddd;
    for (auto p : {ChVector3d(3, 0, 0), ChVector3d(3, 1, 0)}) {
        ddd.push_back(chrono_types::make_shared<ChNodeFEAxyzDDD>(p, ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1)));
        add(ddd.back());
    }
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> rot;
    for (auto p : {ChVector3d(0, -1, 0), ChVector3d(1, -1.2, 0.3), ChVector3d(2, -1, -0.4)}) {
        rot.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QuatFromAngleZ(p.x()))));
        rot.back()->SetPosDt(ChVector3d(0.1, -p.y(), 0.2));
        add(rot.back());
    }
    auto cableEl = [&](int a, int b) {
        auto e = chrono_types::make_shared<ChElementCableANCF>();
        e->SetNodes(cable[a], cable[b]);
        mesh->AddElement(e);
    };
    auto eulerEl = [&](int a, int b) {
        auto e = chrono_types::make_shared<ChElementBeamEuler>();
        e->SetNodes(rot[a], rot[b]);
        mesh->AddElement(e);
    };
    cableEl(0, 1);
    eulerEl(0, 1);
    {
        auto e = chrono_types::make_shared<ChElementBeamANCF_3333>();
        e->SetNodes(dd[0], dd[1], dd[2]);
        mesh->AddElement(e);
    }
    cableEl(1, 2);
    {
        auto e = chrono_types::make_shared<ChElementBeamANCF_3243>();
        e->SetNodes(ddd[0], ddd[1]);
        mesh->AddElement(e);
    }
    eulerEl(1, 2);
    cableEl(2, 0);
    for (unsigned int i = 0; i < mesh->GetNumNodes(); ++i) {
        auto n = mesh->GetNode(i);
        std::cout << 0 << ',' << i;
        if (auto r = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(n)) {
            N(1); V(r->GetPos()); V(r->GetPosDt());
        } else {
            auto x = std::dynamic_pointer_cast<ChNodeFEAxyz>(n);
            N(0); V(x->GetPos()); V(x->GetPosDt());
        }
        std::cout << '\n';
    }

    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    ChContactSurfaceSegmentSet segments(material, mesh.get());
    segments.AddAllSegments(*mesh, 0.015);
    int k = 0;
    for (auto& s : segments.GetSegmentsXYZ()) {
        auto shape = std::static_pointer_cast<ChCollisionShapeSegment>(s->GetCollisionModel()->GetShapeInstance(0).shape);
        std::cout << 1 << ',' << k++ << ",0," << id[s->GetNode(0).get()] << ',' << id[s->GetNode(1).get()] << ','
                  << s->OwnsNode(0) << ',' << s->OwnsNode(1);
        N(shape->radius);
        std::cout << '\n';
    }
    for (auto& s : segments.GetSegmentsXYZRot()) {
        auto shape = std::static_pointer_cast<ChCollisionShapeSegment>(s->GetCollisionModel()->GetShapeInstance(0).shape);
        std::cout << 1 << ',' << k++ << ",1," << id[s->GetNode(0).get()] << ',' << id[s->GetNode(1).get()] << ','
                  << s->OwnsNode(0) << ',' << s->OwnsNode(1);
        N(shape->radius);
        std::cout << '\n';
    }
    std::cout << "1,-1," << segments.GetNumSegments();
    Box(segments.GetAABB());
    std::cout << '\n';

    ChContactSurfaceNodeCloud cloud(material, mesh.get());
    cloud.AddNode(xyz[1], 0.01);
    cloud.DisableSelfCollisions(3);
    cloud.AddAllNodes(*mesh, 0.02);
    cloud.AddNodesFromNodeSet({xyz[2], rot[1], dd[0]}, 0.03);
    k = 0;
    auto cloudRow = [&](int r, const void* node, ChCollisionModel* model) {
        auto shape = std::static_pointer_cast<ChCollisionShapePoint>(model->GetShapeInstance(0).shape);
        std::cout << 2 << ',' << k++ << ',' << r << ',' << id[node];
        N(shape->GetRadius());
        N(model->GetFamilyGroup());
        N(model->GetFamilyMask());
        std::cout << '\n';
    };
    for (auto& n : cloud.GetNodes())
        cloudRow(0, n->GetNode(), n->GetCollisionModel().get());
    for (auto& n : cloud.GetNodesRot())
        cloudRow(1, n->GetNode(), n->GetCollisionModel().get());
    std::cout << "2,-1," << cloud.GetNumNodes() << ',' << cloud.GetNumNodesRot();
    Box(cloud.GetAABB());
    std::cout << '\n';

    ChContactSurfaceMesh surface(material, mesh.get());
    auto trimesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    trimesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0.2}, {2, 0.5, 0}, {0.5, 1.5, 0.3}};
    trimesh->GetIndicesVertices() = {{0, 1, 2}, {2, 1, 3}, {3, 1, 4}, {2, 3, 5}, {1, 2, 5}, {4, 3, 5}};
    surface.ConstructFromTrimesh(trimesh, 0.01);
    surface.DisableSelfCollisions(2);
    auto second = chrono_types::make_shared<ChTriangleMeshConnected>();
    second->GetCoordsVertices() = {{0, 0, 2}, {1, 0, 2}, {0, 1, 2}, {1, 1, 2.5}};
    second->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
    surface.ConstructFromTrimesh(second, 0.05);
    // Vertices by position: the first mesh, then the second.
    std::vector<ChVector3d> verts(trimesh->GetCoordsVertices());
    for (auto& v : second->GetCoordsVertices())
        verts.push_back(v);
    auto vid = [&](const ChVector3d* p) {
        for (size_t i = 0; i < verts.size(); ++i)
            if (verts[i] == *p) return (int)i;
        return -1;
    };
    k = 0;
    for (auto& t : surface.GetTrianglesXYZ()) {
        auto m = t->GetCollisionModel();
        auto shape = std::static_pointer_cast<ChCollisionShapeConnectedTriangle>(m->GetShapeInstance(0).shape);
        std::cout << 3 << ',' << k++;
        for (int i = 0; i < 3; ++i) std::cout << ',' << vid(&t->GetNode(i)->GetPos());
        for (int i = 0; i < 3; ++i) std::cout << ',' << t->OwnsNode(i);
        for (int i = 0; i < 3; ++i) std::cout << ',' << t->OwnsEdge(i);
        std::cout << ',' << vid(shape->eP1) << ',' << vid(shape->eP2) << ',' << vid(shape->eP3);
        N(shape->sradius);
        N(m->GetFamilyGroup());
        std::cout << '\n';
    }
    std::cout << "3,-1," << surface.GetNumTriangles() << ',' << surface.GetNumVertices();
    Box(surface.GetAABB());
    std::cout << '\n';
    std::vector<ChVector3d> vp, vv;
    std::vector<ChVector3i> tri;
    std::vector<ChVector3b> on, oe;
    surface.OutputSimpleMesh(vp, vv, tri, on, oe);
    for (size_t i = 0; i < vp.size(); ++i) {
        std::cout << 4 << ',' << i;
        V(vp[i]);
        V(vv[i]);
        std::cout << '\n';
    }
    for (size_t i = 0; i < tri.size(); ++i) {
        std::cout << 5 << ',' << i << ',' << tri[i].x() << ',' << tri[i].y() << ',' << tri[i].z();
        std::cout << ',' << on[i].x() << ',' << on[i].y() << ',' << on[i].z() << ',' << oe[i].x() << ',' << oe[i].y()
                  << ',' << oe[i].z() << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/surfaces.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/surfaces"
"$out/surfaces" > "$out/cpp.csv"
