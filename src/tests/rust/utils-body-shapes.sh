#!/usr/bin/env bash
# Usage: bash utils-body-shapes.sh BUILD OUT
# Writes from the real chrono/utils/ChBodyGeometry.h and ChUtilsCreators.h, 17 digits, no header:
#   OUT/utils-body-shapes.obj   the Wavefront input: a notched block of quads, a box and a wedge in
#                               sections started by o and g, one of them split by usemtl
#   OUT/utils-body-geometry.csv
#     1,case,mode,a,b,compiled,frame[7],GEOMETRY   an input. mode 0 CreateVisualizationAssets with type a and
#                               create_materials b, 1 CreateCollisionShapes with family a and method b,
#                               2 CalculateAABB and the Has functions, 3 a component of Combine,
#                               4 the result of Combine of the components since the last result
#                               compiled is 1 where the result differs from the documentation
#     2,case,values...          mode 2: AABB min, max, HasCollision, HasVisualizationPrimitives, HasVisualizationMesh
#     5,color[3],segment,spring,radius,resolution,turns   ChTSDAGeometry; its shapes follow as a case
#   OUT/utils-creators.csv
#     1,case,operation,compiled,method,visual,color[3],frame[7],arguments...   see body_shapes_add in
#                               rust/src/wasm/body_shapes.rs for the operations
#                               operation 23: AddTriangleMeshConvexDecomposition (version 0) or V2 (1) of a shallow
#                               arch, with version, vertices counted, triangles counted
#     6,quads...                LoadConvexHulls: the sizes of the hulls, then their points
#   and in both files the bodies of a case
#                               the text input is utils-body-shapes.obj, named part, or by its file in 18 and 19
#     3,case,body,name bytes counted (none for the automatic name),frame[7],mass,inertia[9],fixed,collide,family,envelope,collision shapes,visual shapes
#     4,case,body,0,CShape type,mutable,frame[7],method,static and sliding friction,restitution,E,nu,kn,gn,kt,gt,sizes...
#     4,case,body,1,visual type,mutable,frame[7],has material,color[3],opacity,wireframe,name bytes counted,sizes...
#   GEOMETRY is the layout of Reader::geometry in rust/src/wasm/body_shapes.rs; a mesh result is given as
#   the triangle count and the corners.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-body-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$out/utils-body-shapes.obj" <<'OBJ'
# A notched block, a box and a wedge
v 0 0 0
v 2 0 0
v 2 1 0
v 1 1 0
v 1 2 0
v 0 2 0
v 0 0 1
v 2 0 1
v 2 1 1
v 1 1 1
v 1 2 1
v 0 2 1
f 6 5 4 3 2 1
f 7 8 9 10 11 12
f 1 2 8 7
f 2 3 9 8
f 3 4 10 9
f 4 5 11 10
f 5 6 12 11
f 6 1 7 12
o box
v 3 0 0
v 4 0 0
v 4 1.5 0
v 3 1.5 0
v 3 0 0.5
v 4 0 0.5
v 4 1.5 0.5
v 3 1.5 0.5
f 16 15 14 13
f 17 18 19 20
f 13 14 18 17
usemtl red
f 14 15 19 18
f 15 16 20 19
f 16 13 17 20
g empty
g wedge
v 0 0 2
v 1 0 2
v 0 1 2
v 0 0 3
f 21 23 22
f 21 22 24
f 22 23 24
f 23 21 24
OBJ
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include "chrono/assets/ChVisualShapes.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/geometry/ChLinePoly.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono/utils/ChUtilsCreators.h"
using namespace chrono;
using namespace chrono::utils;
using G = ChBodyGeometry;
std::ofstream file;
int current = 0;

void p(double x) { file << ',' << x; }
void p(const ChVector3d& v) { p(v.x()); p(v.y()); p(v.z()); }
void p(const ChQuaterniond& q) { p(q.e0()); p(q.e1()); p(q.e2()); p(q.e3()); }
void p(const ChColor& c) { p(c.R); p(c.G); p(c.B); }
void p(const ChFramed& f) { p(f.GetPos()); p(f.GetRot()); }
void p(const std::string& s) { p(double(s.size())); for (unsigned char c : s) p(double(c)); }
void corners(const ChTriangleMeshConnected& m) {
    p(double(m.GetNumTriangles()));
    for (unsigned i = 0; i < m.GetNumTriangles(); i++) {
        auto t = m.GetTriangle(i);
        p(t.p1); p(t.p2); p(t.p3);
    }
}

void collision(const ChCollisionShapeInstance& s) {
    auto& c = *s.shape;
    p(double(c.GetType())); p(double(c.IsMutable())); p(s.frame);
    auto m = c.GetMaterial();
    p(m->GetContactMethod() == ChContactMethod::SMC);
    p(m->GetStaticFriction()); p(m->GetSlidingFriction()); p(m->GetRestitution());
    if (auto k = std::dynamic_pointer_cast<ChContactMaterialSMC>(m)) {
        p(k->GetYoungModulus()); p(k->GetPoissonRatio()); p(k->GetKn()); p(k->GetGn()); p(k->GetKt()); p(k->GetGt());
    } else
        for (int i = 0; i < 6; i++) p(0.);
    if (auto x = dynamic_cast<ChCollisionShapeSphere*>(&c)) p(x->GetRadius());
    else if (auto x = dynamic_cast<ChCollisionShapeEllipsoid*>(&c)) p(x->GetAxes());
    else if (auto x = dynamic_cast<ChCollisionShapeRoundedBox*>(&c)) { p(x->GetLengths()); p(x->GetSweepRadius()); }
    else if (auto x = dynamic_cast<ChCollisionShapeBox*>(&c)) p(x->GetLengths());
    else if (auto x = dynamic_cast<ChCollisionShapeRoundedCylinder*>(&c)) { p(x->GetRadius()); p(x->GetHeight()); p(x->GetSweepRadius()); }
    else if (auto x = dynamic_cast<ChCollisionShapeCylinder*>(&c)) { p(x->GetRadius()); p(x->GetHeight()); }
    else if (auto x = dynamic_cast<ChCollisionShapeCapsule*>(&c)) { p(x->GetRadius()); p(x->GetHeight()); }
    else if (auto x = dynamic_cast<ChCollisionShapeCone*>(&c)) { p(x->GetRadius()); p(x->GetHeight()); }
    else if (auto x = dynamic_cast<ChCollisionShapeConvexHull*>(&c)) { p(double(x->GetPoints().size())); for (auto& v : x->GetPoints()) p(v); }
    else if (auto x = dynamic_cast<ChCollisionShapeTriangleMesh*>(&c)) {
        p(x->GetRadius());
        corners(*std::dynamic_pointer_cast<ChTriangleMeshConnected>(x->GetMesh()));
    } else throw 1;
}

void visual(const ChVisualShapeInstance& s, int& lines) {
    auto& c = *s.shape;
    auto mesh = dynamic_cast<ChVisualShapeTriangleMesh*>(&c);
    int code = -1;
    if (dynamic_cast<ChVisualShapeSphere*>(&c)) code = 0;
    if (dynamic_cast<ChVisualShapeBox*>(&c)) code = 1;
    if (dynamic_cast<ChVisualShapeCylinder*>(&c)) code = 2;
    if (dynamic_cast<ChVisualShapeCone*>(&c)) code = 3;
    if (dynamic_cast<ChVisualShapeEllipsoid*>(&c)) code = 4;
    if (dynamic_cast<ChVisualShapeCapsule*>(&c)) code = 5;
    if (dynamic_cast<ChVisualShapeRoundedBox*>(&c)) code = 6;
    if (dynamic_cast<ChVisualShapeRoundedCylinder*>(&c)) code = 7;
    if (mesh) code = 8;
    if (dynamic_cast<ChVisualShapeLine*>(&c)) code = 9;
    if (dynamic_cast<ChVisualShapeSegment*>(&c)) code = 10;
    if (dynamic_cast<ChVisualShapeSpring*>(&c)) code = 11;
    p(double(code)); p(double(mesh ? c.IsMutable() : 0)); p(s.frame);
    p(double(c.GetNumMaterials() > 0));
    if (c.GetNumMaterials()) { p(c.GetMaterial(0)->GetDiffuseColor()); p(c.GetMaterial(0)->GetOpacity()); }
    else { p(ChColor(-1, -1, -1)); p(1.); }
    p(double(s.wireframe));
    p(mesh ? mesh->GetName() : std::string());
    switch (code) {
        case 0: p(dynamic_cast<ChVisualShapeSphere&>(c).GetRadius()); break;
        case 1: p(dynamic_cast<ChVisualShapeBox&>(c).GetLengths()); break;
        case 2: { auto& x = dynamic_cast<ChVisualShapeCylinder&>(c); p(x.GetRadius()); p(x.GetHeight()); break; }
        case 3: { auto& x = dynamic_cast<ChVisualShapeCone&>(c); p(x.GetRadius()); p(x.GetHeight()); break; }
        case 4: p(dynamic_cast<ChVisualShapeEllipsoid&>(c).GetSemiaxes()); break;
        case 5: { auto& x = dynamic_cast<ChVisualShapeCapsule&>(c); p(x.GetRadius()); p(x.GetHeight()); break; }
        case 6: { auto& x = dynamic_cast<ChVisualShapeRoundedBox&>(c); p(x.GetLengths()); p(x.GetSphereRadius()); break; }
        case 7: { auto& x = dynamic_cast<ChVisualShapeRoundedCylinder&>(c); p(x.GetRadius()); p(x.GetHeight()); p(x.GetSphereRadius()); break; }
        case 8: corners(*mesh->GetMesh()); break;
        case 9: p(double(lines++)); break;
        case 11: { auto& x = dynamic_cast<ChVisualShapeSpring&>(c); p(x.GetRadius()); p(double(x.GetResolution())); p(x.GetTurns()); break; }
    }
}

void visuals(std::shared_ptr<ChVisualModel> model, int body) {
    int lines = 0;
    if (model)
        for (auto& s : model->GetShapeInstances()) {
            file << "4," << current << ',' << body << ",1"; visual(s, lines); file << '\n';
        }
}

void result(ChBody& b, int body = 0) {
    auto c = b.GetCollisionModel();
    auto v = b.GetVisualModel();
    file << "3," << current << ',' << body;
    p(b.GetName() == "container_body" ? b.GetName() : std::string()); p(ChFramed(b.GetPos(), b.GetRot())); p(b.GetMass());
    for (int i = 0; i < 9; i++) p(b.GetInertia()(i / 3, i % 3));
    p(double(b.IsFixed())); p(double(b.IsCollisionEnabled()));
    p(double(c ? c->GetFamily() : 0)); p(double(c ? c->GetEnvelope() : float(ChCollisionModel::GetDefaultSuggestedEnvelope())));
    p(double(c ? c->GetNumShapes() : 0)); p(double(v ? v->GetNumShapes() : 0));
    file << '\n';
    if (c)
        for (auto& s : c->GetShapeInstances()) {
            file << "4," << current << ',' << body << ",0"; collision(s); file << '\n';
        }
    visuals(v, body);
}

// The input layout of the geometry. Meshes are given as placed, with an identity placement.
void vertices(const ChTriangleMeshConnected& m) {
    p(double(m.GetNumVertices())); p(double(m.GetNumTriangles()));
    for (auto& v : const_cast<ChTriangleMeshConnected&>(m).GetCoordsVertices()) p(v);
    for (auto& f : const_cast<ChTriangleMeshConnected&>(m).GetIndicesVertices()) { p(double(f.x())); p(double(f.y())); p(double(f.z())); }
}
template <class T, class F> void list(const std::vector<T>& v, F f) { p(double(v.size())); for (auto& x : v) f(x); }
void geometry(const G& g) {
    p(double(!g.vis_model_file.empty()));
    p(g.color_boxes); p(g.color_spheres); p(g.color_cylinders); p(g.color_cones); p(g.color_meshes);
    auto box = [](const G::BoxShape& b) { p(b.pos); p(b.rot); p(b.dims); p(double(b.matID)); p(b.color); };
    auto sphere = [](const G::SphereShape& b) { p(b.pos); p(b.radius); p(double(b.matID)); p(b.color); };
    auto cylinder = [](const G::CylinderShape& b) { p(b.pos); p(b.rot); p(b.radius); p(b.length); p(double(b.matID)); p(b.color); };
    auto cone = [](const G::ConeShape& b) { p(b.pos); p(b.rot); p(b.radius); p(b.length); p(double(b.matID)); p(b.color); };
    auto mesh = [](const G::TrimeshShape& b) {
        p(ChFramed()); p(b.int_point); p(1.); p(b.radius); p(double(b.matID)); p(b.color); p(double(b.is_mutable)); vertices(*b.trimesh);
    };
    list(g.materials, [](const ChContactMaterialData& m) { p(m.mu); p(m.cr); p(m.Y); p(m.nu); p(m.kn); p(m.gn); p(m.kt); p(m.gt); });
    list(g.coll_boxes, box); list(g.coll_spheres, sphere); list(g.coll_cylinders, cylinder); list(g.coll_cones, cone); list(g.coll_meshes, mesh);
    list(g.coll_hulls, [](const G::ConvexHullsShape& h) {
        p(double(h.matID)); p(double(h.is_mutable)); list(h.hulls, [](const std::vector<ChVector3d>& v) { list(v, [](const ChVector3d& x) { p(x); }); });
    });
    list(g.vis_boxes, box); list(g.vis_spheres, sphere); list(g.vis_cylinders, cylinder); list(g.vis_cones, cone); list(g.vis_meshes, mesh);
    list(g.vis_lines, [](const G::LineShape& l) {
        p(l.pos); p(l.rot);
        if (auto s = std::dynamic_pointer_cast<ChLineSegment>(l.line)) { p(2.); p(s->pA); p(s->pB); }
        else { auto y = std::dynamic_pointer_cast<ChLinePoly>(l.line); p(double(y->GetNumPoints())); for (int i = 0; i < y->GetNumPoints(); i++) p(y->Evaluate(double(i) / (y->GetNumPoints() - 1))); }
    });
}
void input(const G& g, int mode, int a, int b, bool compiled, const ChFramed& f = ChFramed()) {
    file << "1," << current << ',' << mode << ',' << a << ',' << b << ',' << compiled; p(f); geometry(g); file << '\n';
}

ChFramed turned(double x, double y, double z, double angle, ChVector3d axis) { return ChFramed(ChVector3d(x, y, z), QuatFromAngleAxis(angle, axis.GetNormalized())); }

void body_geometry(const std::string& obj) {
    const ChFramed F = turned(0.3, -0.2, 0.7, 0.8, {1, 2, -1}), A = turned(-0.4, 0.5, 0.1, 1.1, {0.3, -1, 0.5});
    ChContactMaterialData m0, m1;
    m1.mu = 0.45f; m1.cr = 0.2f; m1.Y = 3e6f; m1.nu = 0.25f; m1.kn = 1e5f; m1.gn = 30; m1.kt = 5e4f; m1.gt = 10;
    G g;
    g.materials = {m0, m1};
    g.coll_boxes.push_back(G::BoxShape(A.GetPos(), A.GetRot(), ChVector3d(0.4, 0.6, 1.0), 1));
    g.coll_boxes.push_back(G::BoxShape(ChVector3d(1, 2, 3), QUNIT, ChBox(0.2, 0.3, 0.5), 0));
    g.coll_boxes[1].color = ChColor(0.1f, 0.2f, 0.3f);
    g.coll_spheres.push_back(G::SphereShape(ChVector3d(0.5, 0, -1), 0.35, 0));
    g.coll_spheres.push_back(G::SphereShape(ChVector3d(-0.5, 1, 0), ChSphere(0.25), 1));
    g.coll_cylinders.push_back(G::CylinderShape(ChVector3d(0, 1, 0), ChVector3d(1, 2, -2), 0.2, 1.4, 1));
    g.coll_cylinders.push_back(G::CylinderShape(ChVector3d(0, -1, 0), F.GetRot(), ChCylinder(0.15, 0.9), 0));
    g.coll_cones.push_back(G::ConeShape(ChVector3d(2, 1, 0), ChVector3d(-1, 0.5, 0.2), 0.3, 0.8, 1));
    g.coll_cones.push_back(G::ConeShape(ChVector3d(2, -1, 0), A.GetRot(), ChCone(0.25, 0.7), 0));
    g.coll_meshes.push_back(G::TrimeshShape(A.GetPos(), A.GetRot(), obj, ChVector3d(0.5, 0.5, 0.5), 0.5, 0.02, 1));
    g.coll_meshes[0].is_mutable = true;
    G visual_only = g;  // shapes that both modes draw
    g.coll_hulls.push_back(G::ConvexHullsShape(obj, 1));
    g.coll_hulls[0].is_mutable = true;
    g.vis_boxes.push_back(G::BoxShape(F.GetPos(), F.GetRot(), ChVector3d(0.3, 0.2, 0.1)));
    g.vis_boxes.push_back(G::BoxShape(A.GetPos(), A.GetRot(), ChVector3d(0.5, 0.2, 0.1)));
    g.vis_boxes[1].color = ChColor(0.9f, 0.8f, 0.1f);
    g.vis_spheres.push_back(G::SphereShape(ChVector3d(0, 0, 1), 0.5));
    g.vis_cylinders.push_back(G::CylinderShape(ChVector3d(0, 1, 1), ChVector3d(0, 1, 0), 0.3, 0.6));
    g.vis_cylinders.push_back(G::CylinderShape(ChVector3d(0, 1, 2), A.GetRot(), 0.3, 0.7));
    g.vis_cylinders[1].color = ChColor(0.2f, 0.9f, 0.4f);
    g.vis_cones.push_back(G::ConeShape(ChVector3d(0, 2, 1), ChVector3d(0, 0, -1), 0.4, 0.6));
    g.vis_cones.push_back(G::ConeShape(ChVector3d(0, 2, 2), F.GetRot(), 0.4, 0.7));
    g.vis_lines.push_back(G::LineShape(F.GetPos(), F.GetRot(), chrono_types::make_shared<ChLineSegment>(ChVector3d(0, 0, 0), ChVector3d(1, 1, 0))));
    auto poly = chrono_types::make_shared<ChLinePoly>(3);
    poly->SetPoint(0, ChVector3d(0, 0, 1)); poly->SetPoint(1, ChVector3d(2, 0, 1)); poly->SetPoint(2, ChVector3d(2, 2, 1));
    g.vis_lines.push_back(G::LineShape(ChVector3d(1, 0, 0), QUNIT, poly));
    g.vis_meshes.push_back(G::TrimeshShape(ChVector3d(0, 0, 3), F.GetRot(), ChTriangleMeshConnected::CreateFromWavefrontFile(obj, true, true), 2.0));
    g.vis_meshes[0].color = ChColor(0.3f, 0.3f, 0.6f);
    g.color_spheres = ChColor(0.25f, 0.5f, 1.0f);
    G file_only = g;
    file_only.vis_model_file = obj;
    G mesh_only;
    mesh_only.vis_meshes = g.vis_meshes;
    G straight = visual_only;  // no rotated box
    straight.coll_boxes.erase(straight.coll_boxes.begin());
    const G empty;
    auto show = [&](G s, int vis, bool materials, bool compiled, const ChFramed& f) {
        current++;
        input(s, 0, vis, materials, compiled, f);
        auto body = chrono_types::make_shared<ChBody>();
        s.CreateVisualizationAssets(body, f, VisualizationType(vis), materials);
        result(*body);
    };
    for (int vis = 0; vis < 4; vis++) {
        show(g, vis, true, vis == 3, F);
        show(file_only, vis, false, vis == 3, ChFramed());
        show(visual_only, vis, vis % 2, false, A);
    }
    show(empty, 1, true, false, F);
    show(file_only, 2, true, false, F);
    show(mesh_only, 3, true, true, F);
    for (int method : {0, 1})
        for (const G* s : {&g, &straight}) {
            current++;
            input(*s, 1, 3 + method, method, false, F);
            auto body = chrono_types::make_shared<ChBody>();
            const_cast<G*>(s)->CreateCollisionShapes(body, F, 3 + method, method ? ChContactMethod::SMC : ChContactMethod::NSC);
            result(*body);
        }
    int index = 0;
    for (G s : {g, straight, empty, mesh_only, file_only}) {
        current++;
        const bool compiled = index == 0 || index == 3 || index == 4;
        input(s, 2, 0, 0, compiled);
        index++;
        // Compiled-quirk rows replay the pre-#693 raw bounds. The ordinary
        // mixed geometry keeps its sweep radius for the corrected C++ query.
        if (compiled) {
            for (auto& mesh : s.coll_meshes)
                mesh.radius = 0;
        }
        auto b = s.CalculateAABB();
        file << "2," << current; p(b.min); p(b.max);
        p(double(s.HasCollision())); p(double(s.HasVisualizationPrimitives())); p(double(s.HasVisualizationMesh()));
        file << '\n';
    }
    // The second set has nothing that Combine drops.
    G plain = straight;
    plain.coll_meshes.clear();
    plain.coll_boxes[0].color = ChColor(-1, -1, -1);
    for (int set = 0; set < 2; set++) {
        current++;
        std::vector<std::pair<ChFramed, G>> parts;
        if (set == 0) parts = {{F, g}, {A, straight}, {ChFramed(), mesh_only}};
        else parts = {{A, plain}, {F, empty}, {F, plain}};
        if (set == 0) parts[0].second.vis_boxes[0].matID = parts[2].second.vis_meshes[0].matID = 1;  // dropped
        if (set == 0) parts[2].second.materials = {m0, m1};
        for (auto& part : parts) input(part.second, 3, 0, 0, set == 0, part.first);
        input(*G::Combine(parts), 4, 0, 0, set == 0);
    }
    for (int k = 0; k < 4; k++) {
        current++;
        ChTSDAGeometry t;
        if (k) t.color = ChColor(0.5f, 0.25f, 0.125f * k);
        if (k & 1) t.vis_segment = chrono_types::make_shared<ChTSDAGeometry::SegmentShape>();
        if (k & 2) t.vis_spring = chrono_types::make_shared<ChTSDAGeometry::SpringShape>(0.06, 150, 15.5);
        file << "5," << current; p(t.color); p(double(k & 1)); p(double((k & 2) / 2)); p(0.06); p(150.); p(15.5); file << '\n';
        auto link = chrono_types::make_shared<ChLinkTSDA>();
        t.CreateVisualizationAssets(link);
        visuals(link->GetVisualModel(), 0);
    }
}

void creators(const std::string& obj, const std::string& folder) {
    ChContactMaterialData data;
    data.mu = 0.45f; data.cr = 0.2f; data.Y = 3e6f; data.nu = 0.25f; data.kn = 1e5f; data.gn = 30; data.kt = 5e4f; data.gt = 10;
    const ChFramed F = turned(0.3, -0.2, 0.7, 0.8, {1, 2, -1});
    const ChVector3d P = F.GetPos();
    const ChQuaterniond Q = F.GetRot();
    for (int method : {0, 1}) {
        auto m = data.CreateMaterial(method ? ChContactMethod::SMC : ChContactMethod::NSC);
        const bool vis = method == 0;
        auto look = chrono_types::make_shared<ChVisualMaterial>();
        look->SetDiffuseColor(ChColor(0.25f, 0.5f, 0.75f));
        std::shared_ptr<ChBody> b;
        auto start = [&](int op, bool compiled, const ChFramed& f, std::vector<double> args) {
            current++;
            file << "1," << current << ',' << op << ',' << compiled << ',' << method << ',' << vis; p(ChColor(0.25f, 0.5f, 0.75f)); p(f);
            for (double x : args) p(x);
            file << '\n';
            b = chrono_types::make_shared<ChBody>();
        };
        start(1, false, F, {0.4}); AddSphereGeometry(b.get(), m, 0.4, P, Q, vis, look); result(*b);
        start(2, false, F, {0.4, 0.6, 0.8}); AddEllipsoidGeometry(b.get(), m, ChVector3d(0.4, 0.6, 0.8), P, Q, vis, look); result(*b);
        start(3, false, F, {0.4, 0.6, 0.8}); AddBoxGeometry(b.get(), m, ChVector3d(0.4, 0.6, 0.8), P, Q, vis, look); result(*b);
        start(4, true, F, {0.3, 0.7}); AddBiSphereGeometry(b.get(), m, 0.3, 0.7, P, Q, vis, look); result(*b);
        start(4, false, ChFramed(P), {0.3, 0.7}); AddBiSphereGeometry(b.get(), m, 0.3, 0.7, P, QUNIT, vis, look); result(*b);
        start(5, false, F, {0.3, 0.7}); AddCapsuleGeometry(b.get(), m, 0.3, 0.7, P, Q, vis, look); result(*b);
        start(6, false, F, {0.3, 0.7}); AddCylinderGeometry(b.get(), m, 0.3, 0.7, P, Q, vis, look); result(*b);
        start(7, false, ChFramed(), {0.3, 1, 2, 3, -1, 0.5, 2}); AddCylinderGeometry(b.get(), m, 0.3, ChVector3d(1, 2, 3), ChVector3d(-1, 0.5, 2), vis, look); result(*b);
        start(8, false, F, {0.3, 0.7}); AddConeGeometry(b.get(), m, 0.3, 0.7, P, Q, vis, look); result(*b);
        start(9, false, F, {0.4, 0.6, 0.8, 0.05}); AddRoundedBoxGeometry(b.get(), m, ChVector3d(0.4, 0.6, 0.8), 0.05, P, Q, vis, look); result(*b);
        start(10, false, F, {0.3, 0.7, 0.05}); AddRoundedCylinderGeometry(b.get(), m, 0.3, 0.7, 0.05, P, Q, vis, look); result(*b);
        start(11, true, ChFramed(P), {1.5, 0.2, 12, 360}); AddTorusGeometry(b.get(), m, 1.5, 0.2, 12, 360, P, QUNIT, vis, look); result(*b);
        start(11, true, F, {1.5, 0.2, 7, 100}); AddTorusGeometry(b.get(), m, 1.5, 0.2, 7, 100, P, Q, vis, look); result(*b);
        start(12, false, F, {0, 0, 0, 1, 0, 0, 0, 1, 0.5}); AddTriangleGeometry(b.get(), m, VNULL, ChVector3d(1, 0, 0), ChVector3d(0, 1, 0.5), "part", P, Q, vis, look); result(*b);
        start(13, false, F, {}); AddTriangleMeshGeometry(b.get(), m, obj, "part", P, Q, vis, look); result(*b);
        start(14, false, F, {2, 1, 0.5, 0.1, 2, -1, 1}); AddBoxContainer(b, m, F, ChVector3d(2, 1, 0.5), 0.1, ChVector3i(2, -1, 1), vis, look); result(*b);
        start(14, false, F, {2, 1, 0.5, 0.1, 0, 2, -1}); AddBoxContainer(b, m, F, ChVector3d(2, 1, 0.5), 0.1, ChVector3i(0, 2, -1), vis, look); result(*b);
        // The decompositions always have a visual shape.
        for (int original : {0, 1}) {
            for (int moved : {0, 1}) {
                const ChFramed f = moved ? F : ChFramed();
                start(15, moved, f, {double(original)}); AddTriangleMeshConvexDecomposition(b.get(), m, obj, "part", f.GetPos(), f.GetRot(), 0.f, original, look); result(*b);
                start(16, moved, f, {double(original)}); AddTriangleMeshConvexDecompositionV2(b.get(), m, obj, "part", f.GetPos(), f.GetRot(), original, look); result(*b);
            }
            for (int moved : {0, 1}) {
                const ChFramed f = moved ? F : ChFramed();
                const ChFramed load = turned(-0.1, 0.2, 0.3, 0.5, {0, 0, 1});
                start(18, moved && original, f, {double(original), load.GetPos().x(), load.GetPos().y(), load.GetPos().z(), load.GetRot().e0(), load.GetRot().e1(), load.GetRot().e2(), load.GetRot().e3(), 100, 50, 32, 0.05, 0.5, 1e-6});
                auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
                ChConvexDecompositionHACDv2 shape;
                if (!LoadConvexMesh(obj, *mesh, shape, load.GetPos(), load.GetRot(), 100, 50, 32, 0.05f, 0.5f, 1e-6f)) throw 2;
                AddConvexCollisionModel(b, m, mesh, shape, f.GetPos(), f.GetRot(), original, look); result(*b);
            }
        }
        {
            start(19, false, F, {});
            auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
            std::vector<std::vector<ChVector3d>> hulls;
            if (!LoadConvexHulls(obj, *mesh, hulls)) throw 3;
            if (!method) {
                file << 6; p(double(hulls.size()));
                for (auto& h : hulls) { p(double(h.size())); for (auto& v : h) p(v); }
                file << '\n';
            }
            AddConvexCollisionModel(b, m, mesh, hulls, P, Q, look); result(*b);
        }
        ChSystemNSC nsc;
        ChSystemSMC smc;
        ChCollisionModel::SetDefaultSuggestedEnvelope(0.03);  // the constructor of ChSystemSMC sets the global 0
        ChSystem* system = method ? static_cast<ChSystem*>(&smc) : &nsc;
        start(17, true, F, {12.5});
        if (!AddTriangleMeshConvexDecompositionSplit(system, m, obj, "part", P, Q, 12.5)) throw 4;
        int k = 0;
        for (auto& body : system->GetBodies()) result(*body, k++);
        for (int bits : {1 | 2, 4 | 8, 15}) {
            start(20, false, F, {2, 1, 0.5, 0.1, double(bits & 1), double(bits >> 1 & 1), double(bits >> 2 & 1), double(bits >> 3)});
            result(*CreateBoxContainer(system, m, ChVector3d(2, 1, 0.5), 0.1, P, Q, bits & 1, bits & 2, bits & 4, bits & 8));
        }
        for (int bits : {1 | 2 | 8 | 16 | 32, 4 | 32, 1 | 4 | 8, 2 | 16}) {
            start(21, false, F, {1.5, 2, 0.1, 10, double(bits & 1), double(bits >> 1 & 1), double(bits >> 2 & 1), double(bits >> 3 & 1), double(bits >> 4 & 1), double(bits >> 5)});
            result(*CreateCylindricalContainerFromBoxes(system, m, 1.5, 2, 0.1, 10, P, Q, bits & 1, bits & 2, bits & 4, bits & 8, bits & 16, bits & 32));
        }
        start(22, false, ChFramed(), {0.3, 1, 2, 3, -1, 0.5, 2}); G::AddVisualizationCylinder(b, ChVector3d(1, 2, 3), ChVector3d(-1, 0.5, 2), 0.3, vis ? look : nullptr); result(*b);
    }
    // A shallow arch, whose parts depend on the concavity of the two decompositions.
    std::vector<ChVector3d> v;
    std::vector<ChVector3i> t;
    const int n = 6;
    for (int i = 0; i <= n; i++)
        for (double r : {2.0, 2.25})
            for (double y : {0.0, 0.5}) {
                const double a = CH_PI * (0.25 + 0.5 * i / n);
                v.push_back(ChVector3d(std::round(256 * r * std::cos(a)) / 256, y, std::round(256 * r * std::sin(a)) / 256));
            }
    auto quad = [&](int a, int b, int c, int d) { t.push_back({a, b, c}); t.push_back({a, c, d}); };
    quad(0, 1, 3, 2);
    for (int i = 0; i < n; i++) {
        const int k = 4 * i;
        quad(k, k + 4, k + 5, k + 1);
        quad(k + 2, k + 3, k + 7, k + 6);
        quad(k, k + 2, k + 6, k + 4);
        quad(k + 1, k + 5, k + 7, k + 3);
    }
    quad(4 * n, 4 * n + 2, 4 * n + 3, 4 * n + 1);
    std::ofstream arch(folder + "/arch.obj");
    arch << std::setprecision(17);
    for (auto& x : v) arch << "v " << x.x() << ' ' << x.y() << ' ' << x.z() << '\n';
    for (auto& f : t) arch << "f " << f.x() + 1 << ' ' << f.y() + 1 << ' ' << f.z() + 1 << '\n';
    arch.close();
    auto m = data.CreateMaterial(ChContactMethod::NSC);
    auto look = chrono_types::make_shared<ChVisualMaterial>();
    look->SetDiffuseColor(ChColor(0.25f, 0.5f, 0.75f));
    for (int version : {0, 1}) {
        current++;
        file << "1," << current << ",23,0,0,1"; p(ChColor(0.25f, 0.5f, 0.75f)); p(ChFramed()); p(double(version));
        p(double(v.size())); for (auto& x : v) p(x);
        p(double(t.size())); for (auto& f : t) { p(double(f.x())); p(double(f.y())); p(double(f.z())); }
        file << '\n';
        auto b = chrono_types::make_shared<ChBody>();
        if (version) AddTriangleMeshConvexDecompositionV2(b.get(), m, folder + "/arch.obj", "part", VNULL, QUNIT, false, look);
        else AddTriangleMeshConvexDecomposition(b.get(), m, folder + "/arch.obj", "part", VNULL, QUNIT, 0.f, false, look);
        result(*b);
    }
}

int main(int, char** argv) {
    const std::string obj = "utils-body-shapes.obj";  // the working folder is OUT
    file.open("utils-body-geometry.csv");
    file << std::setprecision(17);
    body_geometry(obj);
    file.close();
    file.open("utils-creators.csv");
    current = 0;
    creators(obj, argv[1]);
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
(cd "$out" && "$tmp/reference" "$tmp" > /dev/null)  # HACD prints its progress
