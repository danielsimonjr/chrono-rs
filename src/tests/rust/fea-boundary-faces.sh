#!/usr/bin/env bash
# Usage: bash src/tests/rust/fea-boundary-faces.sh BUILD OUT (shared Chrono_core with Chrono::FEA multiphysics)
# Headerless cpp.csv from ChContactSurfaceMesh::AddFacesFromBoundary, for a ChMesh that holds every element type the
# function reads (run 0 to 5) and for the ChFEModel of a hexahedron pair and a tetrahedron pair (run 6 and 7).
# Rows by their first value, with nodes as positions in the node list:
#  0, node, kind (0 xyz, 1 xyzrot, 2 field), position
#  1, element, type, 8 nodes (-1: none), flag, 4 numbers. type: 0 ChElementTetraCorot_4, 1 ChElementTetraCorot_10 (corner
#     nodes), 2 ChElementHexaCorot_8, 3 ANCF 3423, 4 ANCF 3443, 5 ANCF 3833, 6 Reissner, 7 BST, 8 Euler, 9 ANCF 3243,
#     10 ANCF 3333, 11 cable, 12 ChFieldElementTetrahedron4, 13 ChFieldElementHexahedron8. flag: 0 no draw shape, 1 a
#     draw shape, 2 the draw shape of a ChBeamSectionEulerEasyCircular; the numbers are its GetAABB (ymin, ymax, zmin,
#     zmax), or GetThicknessY and GetThicknessZ of an ANCF beam
#  2, run (run 5: the surface already has the faces of the call 0.01, 1, 0, 0), sphere_swept, ccw, include_cable_elements, include_beam_elements, xyz faces, xyzrot faces, field faces
#  3, run, face, nodes (3), owns node (3), owns edge (3), wing nodes (3), sweep radius; the xyz, xyzrot, field lists
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/boundary.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/collision/ChCollisionShapeConnectedTriangle.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementBeamANCF_3243.h"
#include "chrono/fea/ChElementBeamANCF_3333.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementCableANCF.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3443.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_10.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/multiphysics/ChFEModelDeformation.h"
#include "chrono/fea/multiphysics/ChFieldElementHexahedron8.h"
#include "chrono/fea/multiphysics/ChFieldElementTetrahedron4.h"

using namespace chrono;
using namespace chrono::fea;

// The field faces have no getter.
template <auto Member>
struct Access {
    friend auto field_faces(ChContactSurfaceMesh& s) -> std::vector<std::shared_ptr<ChContactTriangleFieldXYZ>>& {
        return s.*Member;
    }
};
template struct Access<&ChContactSurfaceMesh::m_faces_field>;
std::vector<std::shared_ptr<ChContactTriangleFieldXYZ>>& field_faces(ChContactSurfaceMesh& s);

std::map<const void*, int> id;       // node object
std::map<const void*, int> address;  // position that a collision shape points to
int elements = 0;

void N(double x) { std::cout << ',' << x; }

template <class T>
std::shared_ptr<T> node(std::shared_ptr<T> n, int kind) {
    int i = (int)id.size();
    id[static_cast<ChNodeFEAbase*>(n.get())] = i;
    ChVector3d p;
    if constexpr (std::is_same_v<T, ChNodeFEAfieldXYZ>)
        p = *n;
    else
        p = n->GetPos(), address[&n->GetPos()] = i;
    std::cout << 0 << ',' << i << ',' << kind;
    N(p.x()); N(p.y()); N(p.z());
    std::cout << '\n';
    return n;
}

template <class T>
int at(const std::shared_ptr<T>& n) { return id.at(static_cast<ChNodeFEAbase*>(n.get())); }

void element(int type, std::vector<int> nodes, int flag = 0, std::vector<double> numbers = {0, 0, 0, 0}) {
    nodes.resize(8, -1);
    std::cout << 1 << ',' << elements++ << ',' << type;
    for (int n : nodes) std::cout << ',' << n;
    std::cout << ',' << flag;
    for (double x : numbers) N(x);
    std::cout << '\n';
}

template <class T>
void faces(int run, int& k, const std::vector<std::shared_ptr<T>>& list) {
    for (auto& t : list) {
        auto shape = std::static_pointer_cast<ChCollisionShapeConnectedTriangle>(
            t->GetCollisionModel()->GetShapeInstance(0).shape);
        std::cout << 3 << ',' << run << ',' << k++;
        for (auto p : {shape->V1, shape->V2, shape->V3}) std::cout << ',' << address.at(p);
        for (int i = 0; i < 3; ++i) std::cout << ',' << t->OwnsNode(i);
        for (int i = 0; i < 3; ++i) std::cout << ',' << t->OwnsEdge(i);
        for (auto p : {shape->eP1, shape->eP2, shape->eP3}) std::cout << ',' << address.at(p);
        N(shape->sradius);
        std::cout << '\n';
    }
}

void rows(int run, double swept, bool ccw, bool cables, bool beams, ChContactSurfaceMesh& s) {
    std::cout << 2 << ',' << run;
    N(swept);
    std::cout << ',' << ccw << ',' << cables << ',' << beams << ',' << s.GetTrianglesXYZ().size() << ','
              << s.GetTrianglesXYZRot().size() << ',' << field_faces(s).size() << '\n';
    int k = 0;
    faces(run, k, s.GetTrianglesXYZ());
    faces(run, k, s.GetTrianglesXYZRot());
    faces(run, k, field_faces(s));
}

int main() {
    std::cout << std::setprecision(17);
    ChMesh mesh;
    auto xyz = [](double x, double y, double z) {
        return node(chrono_types::make_shared<ChNodeFEAxyz>(ChVector3d(x, y, z)), 0);
    };
    auto slope = [](double x, double y, double z) {
        return node(chrono_types::make_shared<ChNodeFEAxyzD>(ChVector3d(x, y, z), VECT_Z), 0);
    };
    auto rot = [](double x, double y, double z) {
        return node(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(ChVector3d(x, y, z), QuatFromAngleY(x))), 1);
    };
    // The beams come first and the shells before the solids, so that the order of the passes shows.
    auto thick = [](const std::shared_ptr<ChBeamSection>& section) {
        std::vector<double> b(4);
        section->GetDrawShape()->GetAABB(b[0], b[1], b[2], b[3]);
        return b;
    };
    {
        auto material = chrono_types::make_shared<ChMaterialBeamANCF>(1000, 1e7, 0.3, 0.8, 0.8);
        std::vector<std::shared_ptr<ChNodeFEAxyzD>> c;
        for (int i = 0; i < 4; ++i) c.push_back(slope(i, 5, 0.1 * i));
        for (int i = 0; i < 3; ++i) {
            auto e = chrono_types::make_shared<ChElementCableANCF>();
            e->SetNodes(c[i], c[i + 1]);
            auto s = chrono_types::make_shared<ChBeamSectionCableANCF>();
            if (i == 0) s->SetDiameter(0.02);
            if (i == 1) s->SetDrawThickness(0.03, 0.05);
            if (i == 2) s->SetDrawShape(nullptr);
            e->SetSection(s);
            mesh.AddElement(e);
            element(11, {at(c[i]), at(c[i + 1])}, i < 2, i < 2 ? thick(s) : std::vector<double>(4));
        }
        std::vector<std::shared_ptr<ChNodeFEAxyzDD>> d;
        for (auto p : {ChVector3d(0, 6, 0), ChVector3d(2, 6, 0), ChVector3d(1, 6.1, 0)})
            d.push_back(node(chrono_types::make_shared<ChNodeFEAxyzDD>(p, VECT_Y, VECT_Z), 0));
        auto e3 = chrono_types::make_shared<ChElementBeamANCF_3333>();
        e3->SetNodes(d[0], d[1], d[2]);
        e3->SetDimensions(2, 0.04, 0.07);
        e3->SetMaterial(material);
        mesh.AddElement(e3);
        element(10, {at(d[0]), at(d[1])}, 0, {e3->GetThicknessY(), e3->GetThicknessZ(), 0, 0});
        std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> f;
        for (int i = 0; i < 2; ++i)
            f.push_back(node(chrono_types::make_shared<ChNodeFEAxyzDDD>(ChVector3d(i, 7, 0), VECT_X, VECT_Y, VECT_Z), 0));
        auto e2 = chrono_types::make_shared<ChElementBeamANCF_3243>();
        e2->SetNodes(f[0], f[1]);
        e2->SetDimensions(1, 0.02, 0.05);
        e2->SetMaterial(material);
        mesh.AddElement(e2);
        element(9, {at(f[0]), at(f[1])}, 0, {e2->GetThicknessY(), e2->GetThicknessZ(), 0, 0});
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> r;
        for (int i = 0; i < 4; ++i) r.push_back(rot(i, 8, 0));
        for (int i = 0; i < 3; ++i) {
            auto e = chrono_types::make_shared<ChElementBeamEuler>();
            e->SetNodes(r[i], r[i + 1]);
            std::shared_ptr<ChBeamSectionEuler> s;
            if (i == 0) s = chrono_types::make_shared<ChBeamSectionEulerEasyCircular>(0.06, 1e7, 1e6, 1000);
            if (i == 1) s = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.06, 0.08, 1e7, 1e6, 1000);
            if (i == 2) s = chrono_types::make_shared<ChBeamSectionEulerAdvanced>();
            if (i == 2) s->SetDrawShape(nullptr);
            e->SetSection(s);
            mesh.AddElement(e);
            element(8, {at(r[i]), at(r[i + 1])}, i == 0 ? 2 : i == 1 ? 1 : 0, i < 2 ? thick(s) : std::vector<double>(4));
        }
    }
    {
        std::vector<std::shared_ptr<ChNodeFEAxyz>> n;
        for (auto p : {ChVector3d(0, 9, 0), ChVector3d(1, 9, 0), ChVector3d(0, 10, 0), ChVector3d(1, 10, 0.2)})
            n.push_back(xyz(p.x(), p.y(), p.z()));
        auto a = chrono_types::make_shared<ChElementShellBST>();
        a->SetNodes(n[0], n[1], n[2], n[3], nullptr, nullptr);
        mesh.AddElement(a);
        element(7, {at(n[0]), at(n[1]), at(n[2])});
        auto b = chrono_types::make_shared<ChElementShellBST>();
        b->SetNodes(n[2], n[1], n[3], nullptr, nullptr, n[0]);
        mesh.AddElement(b);
        element(7, {at(n[2]), at(n[1]), at(n[3])});
    }
    {
        std::vector<std::shared_ptr<ChNodeFEAxyzrot>> r;
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 3; ++i) r.push_back(rot(i, 11 + j, 0));
        for (int i = 0; i < 2; ++i) {
            auto e = chrono_types::make_shared<ChElementShellReissner4>();
            e->SetNodes(r[i], r[i + 1], r[i + 4], r[i + 3]);
            mesh.AddElement(e);
            element(6, {at(r[i]), at(r[i + 1]), at(r[i + 4]), at(r[i + 3])});
        }
    }
    {
        std::vector<std::shared_ptr<ChNodeFEAxyzDD>> d;
        for (auto p : {ChVector3d(0, 0, 0), ChVector3d(2, 0, 0), ChVector3d(2, 2, 0), ChVector3d(0, 2, 0), ChVector3d(1, 0, 0),
                       ChVector3d(2, 1, 0), ChVector3d(1, 2, 0), ChVector3d(0, 1, 0)})
            d.push_back(node(chrono_types::make_shared<ChNodeFEAxyzDD>(p + ChVector3d(0, 14, 0), VECT_Z, VNULL), 0));
        auto e = chrono_types::make_shared<ChElementShellANCF_3833>();
        e->SetNodes(d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7]);
        mesh.AddElement(e);
        element(5, {at(d[0]), at(d[1]), at(d[2]), at(d[3]), at(d[4]), at(d[5]), at(d[6]), at(d[7])});
        std::vector<std::shared_ptr<ChNodeFEAxyzDDD>> f;
        for (auto p : {ChVector3d(0, 17, 0), ChVector3d(1, 17, 0), ChVector3d(1, 18, 0), ChVector3d(0, 18, 0)})
            f.push_back(node(chrono_types::make_shared<ChNodeFEAxyzDDD>(p, VECT_X, VECT_Y, VECT_Z), 0));
        auto g = chrono_types::make_shared<ChElementShellANCF_3443>();
        g->SetNodes(f[0], f[1], f[2], f[3]);
        mesh.AddElement(g);
        element(4, {at(f[0]), at(f[1]), at(f[2]), at(f[3])});
        std::vector<std::shared_ptr<ChNodeFEAxyzD>> s;
        for (int j = 0; j < 2; ++j)
            for (int i = 0; i < 3; ++i) s.push_back(slope(i, 19 + j, 0));
        for (int i = 0; i < 2; ++i) {
            auto h = chrono_types::make_shared<ChElementShellANCF_3423>();
            h->SetNodes(s[i], s[i + 1], s[i + 4], s[i + 3]);
            mesh.AddElement(h);
            element(3, {at(s[i]), at(s[i + 1]), at(s[i + 4]), at(s[i + 3])});
        }
    }
    {
        std::vector<std::shared_ptr<ChNodeFEAxyz>> h;
        for (int i = 0; i < 3; ++i)
            for (auto p : {ChVector3d(0, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 1, 1), ChVector3d(0, 0, 1)})
                h.push_back(xyz(p.x() + i, p.y() + 22, p.z()));
        for (int i = 0; i < 2; ++i) {
            int b = 4 * i;
            auto e = chrono_types::make_shared<ChElementHexaCorot_8>();
            e->SetNodes(h[b], h[b + 4], h[b + 5], h[b + 1], h[b + 3], h[b + 7], h[b + 6], h[b + 2]);
            mesh.AddElement(e);
            element(2, {at(h[b]), at(h[b + 4]), at(h[b + 5]), at(h[b + 1]), at(h[b + 3]), at(h[b + 7]), at(h[b + 6]),
                        at(h[b + 2])});
        }
    }
    {
        std::vector<std::shared_ptr<ChNodeFEAxyz>> t;
        for (auto p : {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1), ChVector3d(1, 1, 1)})
            t.push_back(xyz(p.x(), p.y() + 24, p.z()));
        auto a = chrono_types::make_shared<ChElementTetraCorot_4>();
        a->SetNodes(t[0], t[1], t[2], t[3]);
        mesh.AddElement(a);
        element(0, {at(t[0]), at(t[1]), at(t[2]), at(t[3])});
        auto b = chrono_types::make_shared<ChElementTetraCorot_10>();
        auto mid = [&](int i, int j) {
            auto p = 0.5 * (t[i]->GetPos() + t[j]->GetPos());
            return xyz(p.x(), p.y(), p.z());
        };
        b->SetNodes(t[4], t[3], t[2], t[1], mid(4, 3), mid(3, 2), mid(2, 4), mid(4, 1), mid(3, 1), mid(2, 1));
        mesh.AddElement(b);
        element(1, {at(t[4]), at(t[3]), at(t[2]), at(t[1])});
    }
    auto material = chrono_types::make_shared<ChContactMaterialSMC>();
    int run = 0;
    auto structural = [&](double swept, bool ccw, bool cables, bool beams) {
        ChContactSurfaceMesh s(material, &mesh);
        s.AddFacesFromBoundary(mesh, swept, ccw, cables, beams);
        rows(run++, swept, ccw, cables, beams, s);
    };
    structural(0, true, true, true);
    structural(0.025, true, true, true);
    structural(0.025, false, true, true);
    structural(0, false, false, true);
    structural(0, true, true, false);
    {
        // A second call adds its faces after those of the first, with their own ownership.
        ChContactSurfaceMesh s(material, &mesh);
        s.AddFacesFromBoundary(mesh, 0.01, true, false, false);
        s.AddFacesFromBoundary(mesh, 0, false, true, false);
        rows(run++, 0, false, true, false, s);
    }

    auto displacement = chrono_types::make_shared<ChFieldDisplacement3D>();
    auto field = [](double x, double y, double z) {
        return node(chrono_types::make_shared<ChNodeFEAfieldXYZ>(ChVector3d(x, y, z)), 2);
    };
    std::vector<std::shared_ptr<ChNodeFEAfieldXYZ>> q;
    for (int i = 0; i < 3; ++i)
        for (auto p : {ChVector3d(0, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 1, 1), ChVector3d(0, 0, 1)})
            q.push_back(field(p.x() + i, p.y() + 30, p.z()));
    for (auto p : {ChVector3d(4, 0, 0), ChVector3d(5, 0, 0), ChVector3d(4, 1, 0), ChVector3d(4, 0, 1), ChVector3d(5, 1, 1)})
        q.push_back(field(p.x(), p.y() + 30, p.z()));
    for (auto& n : q) {
        displacement->AddNode(n);
        address[&displacement->NodeData(n).Vpos()] = at(n);
    }
    // The model visits its elements in the order of a hash of their addresses, and the ownership of nodes and edges
    // follows that order. A new bucket goes to the front of the map, so the elements are added from the last to the
    // first; new elements replace those that share a bucket, until the order is the one of the rows.
    std::vector<std::shared_ptr<ChFieldElement>> kept, wanted;
    std::shared_ptr<ChFEModelDeformation> model;
    int tries = 0;
    for (bool same = false; !same;) {
        if (++tries > 10000) return 1;
        wanted.clear();
        for (int i = 0; i < 2; ++i) {
            int b = 4 * i;
            auto e = chrono_types::make_shared<ChFieldElementHexahedron8>();
            e->SetNodes({q[b], q[b + 4], q[b + 5], q[b + 1], q[b + 3], q[b + 7], q[b + 6], q[b + 2]});
            wanted.push_back(e);
        }
        for (int i = 0; i < 2; ++i) {
            auto e = chrono_types::make_shared<ChFieldElementTetrahedron4>();
            if (i == 0) e->SetNodes(q[12], q[13], q[14], q[15]);
            else e->SetNodes(q[16], q[15], q[14], q[13]);
            wanted.push_back(e);
        }
        kept.insert(kept.end(), wanted.begin(), wanted.end());
        model = chrono_types::make_shared<ChFEModelDeformation>(displacement);
        for (size_t i = wanted.size(); i-- > 0;) model->AddElement(wanted[i]);
        same = true;
        size_t k = 0;
        for (auto ie = model->CreateIteratorOnElements(); !ie->is_end(); ie->next()) same = same && ie->get_element() == wanted[k++];
    }
    for (auto& e : wanted) {
        std::vector<int> n;
        for (unsigned int i = 0; i < e->GetNumNodes(); ++i) n.push_back(id.at(e->GetNode(i).get()));
        element(n.size() == 8 ? 13 : 12, n);
    }
    for (double swept : {0., 0.015}) {
        ChContactSurfaceMesh s(material, nullptr);
        s.AddFacesFromBoundary(model, swept);
        rows(run++, swept, true, true, true, s);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/boundary.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/boundary"
"$out/boundary" > "$out/cpp.csv"
