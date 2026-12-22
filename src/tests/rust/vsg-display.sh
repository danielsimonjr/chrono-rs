#!/usr/bin/env bash
# Usage: bash src/tests/rust/vsg-display.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Runs utils::ChChaseCamera, the input rules of chrono_irrlicht/ChIrrCamera.cpp, PointPointFrame of
# chrono_vsg/ChVisualSystemVSG.cpp and ChVisualShapeFEA. Small types stand in for the vectors and
# the scene node of Irrlicht.
# Headerless cpp.csv, one record per row:
#   0 operation, argument, body position and quaternion, then eye and target of the chase camera
#     after a step of 0.02 s. Operations: 0 none, 1 zoom, 2 turn, 3 raise, 4 state, 5 angle.
#   1 operation, two arguments, then eye, target and up of the Irrlicht camera after one image.
#     Operations: 0 pointer, 1 button (0 left, 1 right), 2 wheel, 3 key (up, down, right, left,
#     page up, page down), 4 start with the vertical axis (1 for Y).
#   2 two points, then position and quaternion of their frame and the distance
#   10 data type, smooth, shrink factor (0 for none), undeformed, range, colormap, mesh color
#   11 node: position, reference, speed, acceleration, field
#   12 tetrahedron: nodes, von Mises strain and stress, hydrostatic strain and stress
#   13 hexahedron: nodes
#   14 beam: section (0 circular with radius and resolution, 1 rectangular with Y and Z), stations
#   15 station: section position and quaternion, selected value
#   16 shell: triangle, resolution
#   17 shell point: position, speed
#   20 vertex: position, color; 21 triangle: vertices, normals (-1 for flat); 22 normal
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
for f in animate updateAnimationState setPosition setTarget isKeyDown isMouseKeyDown; do
    tr -d '\r' < "$root/src/chrono_irrlicht/ChIrrCamera.cpp" | sed -n "/ RTSCamera::$f(/,/^}/p"
done > "$out/camera.inc"
tr -d '\r' < "$root/src/chrono_vsg/ChVisualSystemVSG.cpp" | sed -n '/^ChFrame<> PointPointFrame(/,/^}/p' > "$out/pair.inc"
cat > "$out/display.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

#include <Eigen/Dense>
// SetupInitial of an element is private, because a mesh calls it.
#define private public
#include "chrono/fea/ChMesh.h"
#undef private
#include "chrono/assets/ChVisualShapeFEA.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/fea/ChElementBeamEuler.h"
#include "chrono/fea/ChElementHexaCorot_8.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChElementShellReissner4.h"
#include "chrono/fea/ChElementTetraCorot_4.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChUtilsChaseCamera.h"

using namespace chrono;
using namespace chrono::fea;
using Vec = ChVector3d;

struct Row {
    explicit Row(int code) { std::cout << code; }
    ~Row() { std::cout << '\n'; }
    Row& operator()(double v) { std::cout << ',' << v; return *this; }
    Row& operator()(const Vec& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const ChQuaterniond& q) { return (*this)(q.e0())(q.e1())(q.e2())(q.e3()); }
};

namespace irr {
using f32 = float;
using s32 = int;
namespace core {
const double DEG = 3.1415926535897932384626433832795028841971693993751 / 180.0;
struct vector3df {
    f32 X = 0, Y = 0, Z = 0;
    vector3df() {}
    vector3df(f32 x, f32 y, f32 z) : X(x), Y(y), Z(z) {}
    void set(f32 x, f32 y, f32 z) { X = x; Y = y; Z = z; }
    vector3df operator+(const vector3df& o) const { return {X + o.X, Y + o.Y, Z + o.Z}; }
    vector3df operator-(const vector3df& o) const { return {X - o.X, Y - o.Y, Z - o.Z}; }
    vector3df operator*(f32 v) const { return {X * v, Y * v, Z * v}; }
    vector3df& operator+=(const vector3df& o) { return *this = *this + o; }
    vector3df& operator-=(const vector3df& o) { return *this = *this - o; }
    vector3df crossProduct(const vector3df& p) const { return {Y * p.Z - Z * p.Y, Z * p.X - X * p.Z, X * p.Y - Y * p.X}; }
    vector3df& normalize() {
        double length = X * X + Y * Y + Z * Z;
        if (length == 0) return *this;
        length = 1.0 / std::sqrt(length);
        set((f32)(X * length), (f32)(Y * length), (f32)(Z * length));
        return *this;
    }
    f32 getDistanceFrom(const vector3df& o) const {
        auto d = *this - o;
        return std::sqrt(d.X * d.X + d.Y * d.Y + d.Z * d.Z);
    }
    void rotateXZBy(double degrees, const vector3df& center = vector3df()) {
        double cs = std::cos(degrees * DEG), sn = std::sin(degrees * DEG);
        X -= center.X; Z -= center.Z;
        set((f32)(X * cs - Z * sn), Y, (f32)(X * sn + Z * cs));
        X += center.X; Z += center.Z;
    }
    void rotateXYBy(double degrees, const vector3df& center = vector3df()) {
        double cs = std::cos(degrees * DEG), sn = std::sin(degrees * DEG);
        X -= center.X; Y -= center.Y;
        set((f32)(X * cs - Y * sn), (f32)(X * sn + Y * cs), Z);
        X += center.X; Y += center.Y;
    }
};
struct vector2df {
    f32 X, Y;
    vector2df(f32 x = 0, f32 y = 0) : X(x), Y(y) {}
    void set(f32 x, f32 y) { X = x; Y = y; }
    // Degrees from 0 to 360, opposite to the mathematical direction.
    double getAngle() const {
        double a = -std::atan2((double)Y, (double)X) / DEG;
        return a < 0 ? a + 360 : a;
    }
};
}  // namespace core
struct ISceneNode {
    core::vector3df relative;
    void setPosition(const core::vector3df& p) { relative = p; }
    core::vector3df getPosition() const { return relative; }
    void updateAbsolutePosition() {}
};
}  // namespace irr
using namespace irr;
enum { KEY_UP, KEY_DOWN, KEY_RIGHT, KEY_LEFT, KEY_PRIOR, KEY_NEXT };
struct RTSCamera : ISceneNode {
    enum { MOUSE_BUTTON_LEFT, MOUSE_BUTTON_MIDDLE, MOUSE_BUTTON_RIGHT };
    core::vector3df Pos, Target, oldTarget, UpVector;
    core::vector2df MousePos;
    f32 rotX = 0, rotY = 0, currentZoom = 100, targetMinDistance = 0.6f, targetMaxDistance = 2000;
    f32 zoomSpeed = 1, rotateSpeed = -160, translateSpeed = 0.003f;
    f32 zoomStartX, zoomStartY, rotateStartX, rotateStartY, translateStartX, translateStartY;
    bool zooming = false, rotating = false, translating = false, y_up = false;
    bool Keys[6] = {}, MouseKeys[3] = {};
    core::vector3df getTarget() const { return Target; }
    core::vector3df getUpVector() const { return UpVector; }
    void setPosition(const core::vector3df&);
    void setTarget(const core::vector3df&);
    bool isKeyDown(s32);
    bool isMouseKeyDown(s32);
    void animate();
    void updateAnimationState();
};
#include "camera.inc"
#include "pair.inc"

static Vec V(const core::vector3df& v) { return Vec(v.X, v.Y, v.Z); }

static void chase() {
    auto body = chrono_types::make_shared<ChBody>();
    utils::ChChaseCamera camera(body);
    camera.Initialize(Vec(0.2, 0, 0.5), ChCoordsys<>(Vec(0.4, 0.3, 0.9), QuatFromAngleZ(0.1)), 6, 1.5);
    struct { int step, op; double arg; } script[] = {
        {5, 1, 1}, {6, 1, 1}, {7, 1, -1}, {12, 2, 1}, {13, 2, 1}, {14, 2, -1}, {20, 4, 1}, {26, 1, 1}, {30, 2, 1},
        {34, 4, 2}, {38, 1, 1}, {40, 4, 3}, {44, 1, -1}, {46, 1, 1}, {52, 5, 0.6}, {60, 4, 4}, {61, 1, -1}, {62, 1, -1},
        {63, 1, 1}, {64, 2, -1}, {65, 2, 1}, {66, 3, -1}, {67, 3, -1}, {68, 3, 1}, {74, 4, 0}, {80, 4, 2}, {81, 0, 0}};
    int next = 0;
    for (int i = 0; i < 110; i++) {
        double t = 0.02 * i;
        // The body leaves the tracked view near the end.
        double far = i > 95 ? 12. * (i - 95) : 0;
        body->SetPos(Vec(4 * std::sin(t) + far, 4 - 4 * std::cos(t), 0.3 * std::sin(3 * t)));
        body->SetRot(QuatFromAngleZ(t) * QuatFromAngleY(0.1 * std::sin(2 * t)));
        int op = 0;
        double arg = 0;
        if (next < 27 && script[next].step == i) {
            op = script[next].op;
            arg = script[next++].arg;
        }
        if (op == 1) camera.Zoom((int)arg);
        if (op == 2) camera.Turn((int)arg);
        if (op == 3) camera.Raise((int)arg);
        if (op == 4) camera.SetState((utils::ChChaseCamera::State)(int)arg);
        if (op == 5) camera.SetCameraAngle(arg);
        camera.Update(0.02);
        Row(0)(op)(arg)(body->GetPos())(body->GetRot())(camera.GetCameraPos())(camera.GetTargetPos());
    }
}

static void orbit(bool y_up) {
    RTSCamera c;
    c.y_up = y_up;
    c.UpVector = y_up ? core::vector3df(0, 1, 0) : core::vector3df(0, 0, 1);
    c.translateSpeed = 0.05f;
    c.setPosition(y_up ? core::vector3df(3, 2, -4) : core::vector3df(3, -4, 2));
    c.setTarget(core::vector3df(0.5f, 0.2f, 0.3f));
    struct { int op; double a, b; } script[] = {
        {4, (double)y_up, 0}, {0, 0.4, 0.5}, {0, 0.5, 0.5}, {1, 0, 1}, {0, 0.55, 0.52}, {0, 0.6, 0.45}, {0, 0.3, 0.4}, {1, 0, 0},
        {0, 0.7, 0.7}, {2, 1, 0}, {2, -3, 0}, {3, 0, 1}, {0, 0.7, 0.7}, {0, 0.7, 0.7}, {3, 0, 0}, {3, 1, 1}, {0, 0.7, 0.7}, {3, 1, 0},
        {3, 2, 1}, {0, 0.7, 0.7}, {3, 2, 0}, {3, 3, 1}, {0, 0.7, 0.7}, {3, 3, 0}, {3, 4, 1}, {0, 0.7, 0.7}, {3, 4, 0}, {3, 5, 1},
        {0, 0.7, 0.7}, {3, 5, 0}, {0, 0.2, 0.3}, {1, 0, 1}, {0, 0.25, 0.35}, {1, 0, 0}, {0, 0.5, 0.5}, {1, 0, 1}, {1, 1, 1}, {0, 0.49, 0.5},
        {0, 0.48, 0.5}, {0, 0.51, 0.5}};
    for (auto& s : script) {
        if (s.op == 0) c.MousePos = core::vector2df((f32)s.a, (f32)s.b);
        if (s.op == 1) c.MouseKeys[s.a == 0 ? 0 : 2] = s.b != 0;
        if (s.op == 2) c.currentZoom -= (f32)s.a * 0.05f * c.zoomSpeed;
        if (s.op == 3) {
            // The C++ keeps the start of the first translation, which matters only for the mouse.
            c.Keys[(int)s.a] = s.b != 0;
            c.translating = false;
        }
        c.animate();
        c.ISceneNode::setPosition(c.Pos);
        Row(1)(s.op)(s.a)(s.b)(V(c.Pos))(V(c.Target))(V(c.UpVector));
    }
    if (!y_up)
        return;
    // One drag with the right button.
    RTSCamera d;
    d.y_up = true;
    d.UpVector = core::vector3df(0, 1, 0);
    d.translateSpeed = 0.05f;
    d.setPosition(core::vector3df(3, 2, -4));
    d.setTarget(core::vector3df(0.5f, 0.2f, 0.3f));
    struct { int op; double a, b; } drag[] = {{4, 1, 0}, {0, 0.4, 0.5}, {1, 1, 1}, {0, 0.6, 0.45}, {0, 0.7, 0.3}, {0, 0.1, 0.9}, {1, 1, 0}, {0, 0.2, 0.2}};
    for (auto& s : drag) {
        if (s.op == 0) d.MousePos = core::vector2df((f32)s.a, (f32)s.b);
        if (s.op == 1) d.MouseKeys[2] = s.b != 0;
        d.animate();
        d.ISceneNode::setPosition(d.Pos);
        Row(1)(s.op)(s.a)(s.b)(V(d.Pos))(V(d.Target))(V(d.UpVector));
    }
}

// Nodes of all meshes, in the order of their rows.
static std::vector<std::shared_ptr<ChNodeFEAxyz>> nodes;
static int id(const std::shared_ptr<ChNodeFEAbase>& n) {
    for (size_t i = 0; i < nodes.size(); i++)
        if (nodes[i] == n) return (int)i;
    return -1;
}

static void dump(std::shared_ptr<ChMesh> mesh, ChVisualShapeFEA::DataType type, bool smooth, double shrink, bool undeformed, double low, double high,
                 ChColormap::Type colormap, int beam_resolution, int shell_resolution) {
    using D = ChVisualShapeFEA::DataType;
    auto vis = chrono_types::make_shared<ChVisualShapeFEA>();
    ChColor color(0.3f, 0.6f, 0.9f);
    vis->SetFEMdataType(type);
    vis->SetSmoothFaces(smooth);
    if (shrink > 0) vis->SetShrinkElements(true, shrink);
    vis->SetDrawInUndeformedReference(undeformed);
    vis->SetColormapRange(low, high);
    vis->SetColormap(colormap);
    vis->SetDefaultMeshColor(color);
    vis->SetBeamResolution(beam_resolution);
    vis->SetShellResolution(shell_resolution);
    // A mesh updates its display shape before its elements.
    mesh->Update(0, UpdateFlags::UPDATE_ALL);
    mesh->AddVisualShapeFEA(vis);
    mesh->Update(0, UpdateFlags::UPDATE_ALL);
    Row(10)((int)type)(smooth)(shrink)(undeformed)(low)(high)((int)colormap)(color.R)(color.G)(color.B);
    for (auto& element : mesh->GetElements()) {
        if (auto e = std::dynamic_pointer_cast<ChElementTetraCorot_4>(element)) {
            Row(12)(id(e->GetNode(0)))(id(e->GetNode(1)))(id(e->GetNode(2)))(id(e->GetNode(3)))(e->GetStrain().GetEquivalentVonMises())(
                e->GetStress().GetEquivalentVonMises())(e->GetStrain().GetEquivalentMeanHydrostatic())(e->GetStress().GetEquivalentMeanHydrostatic());
        } else if (std::dynamic_pointer_cast<ChElementHexaCorot_8>(element)) {
            Row r(13);
            for (int i = 0; i < 8; i++) r(id(element->GetNode(i)));
        } else if (auto beam = std::dynamic_pointer_cast<ChElementBeamEuler>(element)) {
            bool circular = std::dynamic_pointer_cast<ChBeamSectionShapeCircular>(beam->GetSection()->GetDrawShape()) != nullptr;
            Row(14)(!circular)(circular ? 0.05 : 0.06)(circular ? 10 : 0.1)(beam_resolution);
            for (int i = 0; i < beam_resolution; i++) {
                double eta = -1.0 + (2.0 * i / (beam_resolution - 1));
                Vec p, f, m;
                ChQuaterniond q;
                beam->EvaluateSectionFrame(eta, p, q);
                double v = 0;
                if (type >= D::ELEM_BEAM_MX && type <= D::ELEM_BEAM_TZ) {
                    beam->EvaluateSectionForceTorque(eta, f, m);
                    double all[] = {m.x(), m.y(), m.z(), f.x(), f.y(), f.z()};
                    v = all[(int)type - (int)D::ELEM_BEAM_MX];
                } else if (type == D::NODE_SPEED_NORM) {
                    beam->EvaluateSectionVelocity(eta, f, m);
                    v = f.Length();
                }
                Row(15)(p)(q)(v);
            }
        } else if (auto shell = std::dynamic_pointer_cast<ChElementShell>(element)) {
            int n = shell_resolution;
            bool triangle = shell->IsTriangleShell();
            Row(16)(triangle)(n);
            for (int i = 0; i < n; i++)
                for (int j = 0; j < n && (!triangle || i + j < n); j++) {
                    double u = triangle ? (double)i / (n - 1) : -1.0 + (2.0 * i / (n - 1));
                    double v = triangle ? (double)j / (n - 1) : -1.0 + (2.0 * j / (n - 1));
                    Vec p, s;
                    shell->EvaluateSectionPoint(u, v, p);
                    shell->EvaluateSectionVelNorm(u, v, s);
                    Row(17)(p)(s.Length());
                }
        }
    }
    auto shapes = mesh->GetVisualModel()->GetShapeInstances();
    auto tri = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(shapes[shapes.size() - 2].shape)->GetMesh();
    for (size_t i = 0; i < tri->GetCoordsVertices().size(); i++) {
        auto c = tri->GetCoordsColors()[i];
        Row(20)(tri->GetCoordsVertices()[i])(c.R)(c.G)(c.B);
    }
    for (size_t i = 0; i < tri->GetIndicesVertices().size(); i++) {
        auto t = tri->GetIndicesVertices()[i];
        auto n = smooth ? tri->GetIndicesNormals()[i] : ChVector3i(-1, -1, -1);
        Row(21)(t.x())(t.y())(t.z())(n.x())(n.y())(n.z());
    }
    if (smooth)
        for (auto& n : tri->GetCoordsNormals()) Row(22)(n);
}

static void meshes() {
    using D = ChVisualShapeFEA::DataType;
    using M = ChColormap::Type;
    auto node = [](double x, double y, double z) {
        auto n = chrono_types::make_shared<ChNodeFEAxyz>(Vec(x, y, z));
        nodes.push_back(n);
        return n;
    };
    auto solids = chrono_types::make_shared<ChMesh>();
    auto steel = chrono_types::make_shared<ChContinuumElastic>(2e5, 0.3, 100);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> a = {node(0, 0, 0), node(1, 0, 0), node(0, 1, 0), node(0, 0, 1), node(1, 1, 1)};
    auto t1 = chrono_types::make_shared<ChElementTetraCorot_4>();
    t1->SetNodes(a[0], a[1], a[2], a[3]);
    auto t2 = chrono_types::make_shared<ChElementTetraCorot_4>();
    t2->SetNodes(a[1], a[4], a[2], a[3]);
    std::vector<std::shared_ptr<ChNodeFEAxyz>> b;
    for (int z = 0; z < 2; z++)
        for (auto xy : {std::pair<int, int>{0, 0}, {1, 0}, {1, 1}, {0, 1}}) b.push_back(node(3 + xy.first, xy.second, 0.7 * z));
    auto h = chrono_types::make_shared<ChElementHexaCorot_8>();
    h->SetNodes(b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
    t1->SetMaterial(steel);
    t2->SetMaterial(steel);
    h->SetMaterial(steel);
    for (auto& n : nodes) solids->AddNode(n);
    solids->AddElement(t1);
    solids->AddElement(t2);
    solids->AddElement(h);

    auto beams = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> r;
    for (int i = 0; i < 3; i++) {
        r.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(Vec(0.8 * i, 2, 0.1 * i))));
        beams->AddNode(r.back());
    }
    std::shared_ptr<ChBeamSectionEuler> round = chrono_types::make_shared<ChBeamSectionEulerEasyCircular>(0.1, 1e6, 4e5, 1000.);
    std::shared_ptr<ChBeamSectionEuler> flat = chrono_types::make_shared<ChBeamSectionEulerEasyRectangular>(0.06, 0.1, 1e6, 4e5, 1000.);
    for (int i = 0; i < 2; i++) {
        auto e = chrono_types::make_shared<ChElementBeamEuler>();
        e->SetNodes(r[i], r[i + 1]);
        e->SetSection(i ? flat : round);
        beams->AddElement(e);
    }

    auto shells = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyzrot>> s;
    for (auto xy : {std::pair<int, int>{0, 0}, {1, 0}, {1, 1}, {0, 1}}) {
        s.push_back(chrono_types::make_shared<ChNodeFEAxyzrot>(ChFrame<>(Vec(5 + xy.first, xy.second, 0))));
        shells->AddNode(s.back());
    }
    auto elastic = chrono_types::make_shared<ChElasticityReissnerIsothropic>(1e6, 0.3);
    auto q = chrono_types::make_shared<ChElementShellReissner4>();
    q->SetNodes(s[0], s[1], s[2], s[3]);
    q->AddLayer(0.05, 0, chrono_types::make_shared<ChMaterialShellReissner>(elastic));
    shells->AddElement(q);

    auto triangles = chrono_types::make_shared<ChMesh>();
    std::vector<std::shared_ptr<ChNodeFEAxyz>> t = {node(7, 0, 0), node(8, 0, 0.1), node(7.2, 1, 0)};
    auto bst = chrono_types::make_shared<ChElementShellBST>();
    bst->SetNodes(t[0], t[1], t[2], nullptr, nullptr, nullptr);
    bst->AddLayer(0.01, 0, chrono_types::make_shared<ChMaterialShellKirchhoff>(chrono_types::make_shared<ChElasticityKirchhoffIsothropic>(1e6, 0.3)));
    for (auto& n : t) triangles->AddNode(n);
    triangles->AddElement(bst);

    ChSystemSMC system;
    for (auto& m : {solids, beams, shells, triangles})
        for (auto& e : m->GetElements()) std::static_pointer_cast<ChElementBase>(e)->SetupInitial(&system);
    for (size_t i = 0; i < nodes.size(); i++) {
        double k = (double)i;
        nodes[i]->SetPos(nodes[i]->GetX0() + Vec(0.05 * std::sin(k), 0.04 * std::cos(2 * k), 0.03 * std::sin(3 * k)));
        nodes[i]->SetPosDt(Vec(0.3 * std::cos(k), 0.2 * std::sin(k), 0.1 * k));
        nodes[i]->SetPosDt2(Vec(std::sin(k), std::cos(k), 0.5 * std::sin(2 * k)));
        Row(11)(nodes[i]->GetPos())(nodes[i]->GetX0())(nodes[i]->GetPosDt())(nodes[i]->GetPosDt2())(0);
    }
    for (int i = 0; i < 3; i++) {
        r[i]->SetPos(r[i]->GetPos() + Vec(0.01 * i, 0.03 * i * i, -0.02 * i));
        r[i]->SetRot(QuatFromAngleZ(0.1 * i) * QuatFromAngleX(0.05 * i));
        r[i]->SetPosDt(Vec(0.1 * i, 0.2, 0));
    }
    for (int i = 0; i < 4; i++) {
        s[i]->SetPos(s[i]->GetPos() + Vec(0, 0.02 * i, 0.05 * std::sin(2. * i)));
        s[i]->SetPosDt(Vec(0.1 * i, 0, 0.3));
    }
    dump(solids, D::SURFACE, false, 0, false, 0, 1, M::JET, 3, 3);
    dump(solids, D::SURFACE, true, 0.8, false, 0, 1, M::JET, 3, 3);
    dump(solids, D::NODE_DISP_NORM, true, 0, false, 0, 0.08, M::VIRIDIS, 3, 3);
    dump(solids, D::NODE_DISP_X, false, 0, true, -0.05, 0.05, M::FAST, 3, 3);
    dump(solids, D::NODE_SPEED_NORM, false, 0.5, true, 0, 1.5, M::JET, 3, 3);
    dump(solids, D::NODE_SPEED_Z, false, 0, false, 0, 1, M::PLASMA, 3, 3);
    dump(solids, D::NODE_ACCEL_Y, true, 0, false, -1, 1, M::JET, 3, 3);
    dump(solids, D::ELEM_STRAIN_VONMISES, false, 0, false, 0, 0.1, M::JET, 3, 3);
    dump(solids, D::ELEM_STRESS_VONMISES, false, 0, false, 0, 2e4, M::JET, 3, 3);
    dump(solids, D::ELEM_STRAIN_HYDROSTATIC, false, 0, false, -0.1, 0.1, M::JET, 3, 3);
    dump(solids, D::ELEM_STRESS_HYDROSTATIC, false, 0, false, -2e4, 2e4, M::JET, 3, 3);
    dump(beams, D::SURFACE, true, 0, false, 0, 1, M::JET, 3, 3);
    for (auto d : {D::ELEM_BEAM_MX, D::ELEM_BEAM_MY, D::ELEM_BEAM_MZ, D::ELEM_BEAM_TX, D::ELEM_BEAM_TY, D::ELEM_BEAM_TZ, D::NODE_SPEED_NORM})
        dump(beams, d, false, 0, false, -10, 10, M::JET, 4, 3);
    dump(shells, D::SURFACE, true, 0, false, 0, 1, M::JET, 3, 4);
    dump(shells, D::NODE_SPEED_NORM, false, 0, false, 0, 0.5, M::JET, 3, 3);
    dump(triangles, D::SURFACE, false, 0, false, 0, 1, M::JET, 3, 4);
    dump(triangles, D::NODE_SPEED_NORM, false, 0, false, 0, 2, M::JET, 3, 3);
}

int main(int, char** argv) {
    SetChronoDataPath(argv[1]);
    std::cout << std::setprecision(17);
    chase();
    orbit(false);
    orbit(true);
    for (auto& p : std::vector<std::pair<Vec, Vec>>{{Vec(0, 0, 0), Vec(1, 0, 0)}, {Vec(0, 0, 0), Vec(0, 2, 0)}, {Vec(0, 0, 1), Vec(0, 0, -3)}, {Vec(1, 2, 3), Vec(-2, 0.5, 4)}, {Vec(0.1, 5, 0), Vec(0.1000001, -7, 0)}}) {
        double length;
        auto f = PointPointFrame(p.first, p.second, length);
        Row(2)(p.first)(p.second)(f.GetPos())(f.GetRot())(length);
    }
    meshes();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$out/display.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/display"
"$out/display" "$root/data/" > "$out/cpp.csv"
