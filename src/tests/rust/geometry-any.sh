#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash geometry-any.sh /path/to/chrono-build /path/to/output
#
# The ChGeometry base calls of every concrete geometry class, the class
# archives, and the archives of the collision shapes and models.
# OUT/geometry-any.csv, one row per sample. Column 1 is the kind:
#   0 a geometry: class index (order of GEOMETRY_CLASSES), 0 for the default
#     constructor or 1 for the object on the matching line of
#     geometry-archive.txt, GetType, GetManifoldDimension, IsClosed,
#     IsClosedU, IsClosedV, IsClosedW, GetComplexity (-1 without the call),
#     GetBoundingBox min and max, GetBoundingSphereRadius (-1 if infinite),
#     1 and Evaluate(0.2, 0.4, 0.9), or 0,0,0,0 where C++ cannot evaluate. All
#     after Update, which changes nothing.
#     The lines had SetComplexity(45) and SetClosed(false) before, the Bezier
#     line SetClosed(true).
#   1 a cam: follower type, base radius, origin, phase, negative, internal,
#     complexity after SetComplexity(45), IsClosed after SetClosed(false),
#     Evaluate(0.3), and GetWeight at 0, 0.2, 0.6 and 1 with a
#     ChFunctionSequence of weights 0.5 and 2.
#   2 ChPropertyT::SetSize from two items to one and then four: kind (0
#     scalar, 1 vector, 2 quaternion, 3 color), then the size and the data
#     after each call.
#   3 surface bases: rational flag, u, v, first u and v control, then R, dRdu,
#     dRdv, d2Rdudu, d2Rdvdv, d2Rdudv by u index then v index. R comes from
#     the compiled BasisEvaluate; see bases() for the derivatives.
# OUT/geometry-archive.txt and OUT/collision-archive.txt: a name, a tab and
# the ChArchiveOutJSON document without line breaks.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/geometry-any.cpp" <<'CPP'
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/core/ChRotation.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSequence.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/geometry/ChBasisToolsNurbs.h"
#include "chrono/geometry/ChLineBSpline.h"
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/geometry/ChLineCam.h"
#include "chrono/geometry/ChLineNurbs.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLinePoly.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChProperty.h"
#include "chrono/geometry/ChSurfaceNurbs.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/geometry/ChTriangleMeshSoup.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
using namespace chrono;
template <class T, class... A> std::shared_ptr<T> make(A&&... a) { return chrono_types::make_shared<T>(std::forward<A>(a)...); }
template <class T> void save(std::ofstream& file, const std::string& name, T& item, const char* key) {
    std::ostringstream text;
    { ChArchiveOutJSON archive(text); archive << CHNVP(item, key); }
    file << name << '\t';
    for (char c : text.str())
        if (c != '\n' && c != '\t')
            file << c;
    file << '\n';
}
void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void geometry(int index, int variant, ChGeometry& g, bool evaluate) {
    g.Update();
    std::cout << 0 << ',' << index << ',' << variant << ',' << int(g.GetType()) << ',' << g.GetManifoldDimension() << ',';
    int closed[4] = {-1, -1, -1, -1}, complexity = -1;
    ChVector3d p = VNULL;
    if (auto line = dynamic_cast<ChLine*>(&g)) {
        line->SetComplexity(45);
        // A Bezier line stays open and a cam closed.
        line->SetClosed(index == 13);
        closed[0] = line->IsClosed();
        complexity = line->GetComplexity();
        if (evaluate) p = line->Evaluate(0.2);
    } else if (auto surface = dynamic_cast<ChSurface*>(&g)) {
        closed[1] = surface->IsClosedU();
        closed[2] = surface->IsClosedV();
        if (evaluate) p = surface->Evaluate(0.2, 0.4);
    } else if (auto volume = dynamic_cast<ChVolume*>(&g)) {
        closed[1] = volume->IsClosedU();
        closed[2] = volume->IsClosedV();
        closed[3] = volume->IsClosedW();
        if (evaluate) p = volume->Evaluate(0.2, 0.4, 0.9);
    }
    std::cout << closed[0] << ',' << closed[1] << ',' << closed[2] << ',' << closed[3] << ',' << complexity;
    // The empty Bezier line has no curve to bound.
    auto b = index == 13 ? ChAABB() : g.GetBoundingBox();
    put(b.min);
    put(b.max);
    double r = index == 13 ? INFINITY : g.GetBoundingSphereRadius();
    std::cout << ',' << (std::isinf(r) ? -1 : r) << ',' << evaluate;
    put(p);
    std::cout << '\n';
}
template <class P, class V, class F> void property(int kind, V a, V b, F print) {
    P p;
    p.data = {a, b};
    std::cout << 2 << ',' << kind;
    for (size_t n : {1, 4}) {
        p.SetSize(n);
        std::cout << ',' << p.GetSize();
        for (auto& x : p.data) print(x);
    }
    std::cout << '\n';
}
// Both C++ BasisEvaluateDeriv overloads of the surface classes fill one-row
// vectors N_u and N_v with BasisEvaluate and then read N_u(1, i) and N_u(2, i)
// out of bounds (ChBasisToolsBSpline.h:273, :310, ChBasisToolsNurbs.h:215, :270),
// so only R of BasisEvaluate is a usable reference. The derivatives here use
// the C++ formulas with the tables of the compiled curve function, except the
// mixed NURBS term: ChBasisToolsNurbs.h:310-313 pairs N_u' N_v with dW/du and
// N_u N_v' with dW/dv; here each takes the other weight derivative, as the
// quotient rule gives.
void bases(bool rational, double u, double v) {
    const int p = 2, n = 3;
    ChVectorDynamic<> ku(7), kv(7);
    ku << 0, 0, 0, 0.5, 2, 2, 2;
    kv << -1, -1, -1, 0.25, 1, 1, 1;
    ChMatrixDynamic<> w(4, 4);
    w << 1, 0.5, 2, 1, 3, 1, 0.25, 1, 1, 2, 1, 0.75, 0.5, 1, 1, 2;
    ChMatrixDynamic<> R(n, n);
    if (rational)
        ChBasisToolsNurbsSurfaces::BasisEvaluate(p, p, u, v, w, ku, kv, R);
    else {
        ChBasisToolsBSplineSurfaces::BasisEvaluate(p, p, u, v, ku, kv, R);
        w.setOnes();
    }
    int su = ChBasisToolsBSpline::FindSpan(p, u, ku), sv = ChBasisToolsBSpline::FindSpan(p, v, kv);
    ChMatrixDynamic<> U(3, n), V(3, n);
    ChBasisToolsBSpline::BasisEvaluateDeriv(p, su, u, ku, U);
    ChBasisToolsBSpline::BasisEvaluateDeriv(p, sv, v, kv, V);
    // W and its derivatives: 1, u, v, uu, vv, uv.
    const int a[6] = {0, 1, 0, 2, 0, 1}, b[6] = {0, 0, 1, 0, 2, 1};
    double W[6] = {};
    for (int k = 0; k < 6; k++)
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) W[k] += U(a[k], i) * V(b[k], j) * w(su - p + i, sv - p + j);
    std::cout << 3 << ',' << rational << ',' << u << ',' << v << ',' << su - p << ',' << sv - p;
    for (int k = 0; k < 6; k++)
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++) {
                double wi = w(su - p + i, sv - p + j), N[6], d = 0;
                for (int m = 0; m < 6; m++) N[m] = U(a[m], i) * V(b[m], j);
                double w1 = W[0], w2 = w1 * w1, w3 = w2 * w1;
                if (k == 0) d = R(i, j);
                if (k == 1 || k == 2) d = (N[k] * w1 - N[0] * W[k]) * wi / w2;
                if (k == 3 || k == 4)
                    d = wi * (N[k] / w1 - 2 * N[k - 2] * W[k - 2] / w2 - N[0] * W[k] / w2 + 2 * N[0] * W[k - 2] * W[k - 2] / w3);
                if (k == 5) d = wi * (N[5] / w1 - N[1] * W[2] / w2 - N[2] * W[1] / w2 - N[0] * W[5] / w2 + 2 * N[0] * W[1] * W[2] / w3);
                std::cout << ',' << d;
            }
    std::cout << '\n';
}
void geometries(std::ofstream& file) {
    std::vector<std::shared_ptr<ChGeometry>> empty = {
        make<ChSphere>(), make<ChEllipsoid>(), make<ChBox>(), make<ChCylinder>(), make<ChCapsule>(), make<ChCone>(),
        make<ChRoundedBox>(), make<ChRoundedCylinder>(), make<ChTriangle>(), make<ChLineSegment>(), make<ChLineArc>(),
        make<ChLinePath>(), make<ChLinePoly>(), make<ChLineBezier>(), make<ChLineBSpline>(), make<ChLineNurbs>(),
        make<ChLineCamTranslatingInline>(), make<ChLineCamTranslatingOffset>(), make<ChLineCamTranslatingFlat>(),
        make<ChLineCamOscillatingRoller>(), make<ChLineCamOscillatingFlat>(), make<ChSurfaceNurbs>(),
        make<ChTriangleMeshConnected>(), make<ChTriangleMeshSoup>()};
    for (int i = 0; i < int(empty.size()); i++)
        geometry(i, 0, *empty[i], i < 8 || i == 9 || i == 12 || i == 14 || i == 15 || i == 21);
    int line = 0;
    auto full = [&](int index, auto item, bool evaluate) {
        save(file, "item" + std::to_string(line++), *item, "geometry");
        geometry(index, 1, *item, evaluate);
    };
    full(0, make<ChSphere>(0.3), true);
    full(1, make<ChEllipsoid>(1, 2, 3), true);
    full(2, make<ChBox>(1, 2, 3), true);
    full(3, make<ChCylinder>(0.25, 1.5), true);
    full(4, make<ChCapsule>(0.25, 1.5), true);
    full(5, make<ChCone>(0.25, 1.5), true);
    full(6, make<ChRoundedBox>(1, 2, 3, 0.125), true);
    full(7, make<ChRoundedCylinder>(0.75, 2, 0.125), true);
    full(8, make<ChTriangle>(ChVector3d(1, 2, 3), ChVector3d(-4, 5, 6), ChVector3d(7, 8, 10)), false);
    full(9, make<ChLineSegment>(ChVector3d(1, 2, 3), ChVector3d(-4, 5, 6)), true);
    full(10, make<ChLineArc>(ChCoordsysd({1, 2, 3}, QUNIT), 2, 0.125, 1.25, true), true);
    auto path = make<ChLinePath>();
    path->AddSubLine(make<ChLineSegment>(VNULL, ChVector3d(1, 0, 0)), 0.125);
    path->AddSubLine(make<ChLineArc>(ChCoordsysd({1, 1, 0}), 1, -1.5, 0.25, true), 0.5);
    path->AddSubLine(make<ChLineBSpline>(), 2);
    full(11, path, true);
    std::vector<ChVector3d> points = {{0, 0, 0}, {1, 2, 0}, {2, -1, 1}, {4, 0, 3}};
    ChVectorDynamic<> knots(7), weights(4);
    knots << 0, 0, 0, 0.375, 1, 1, 1;
    weights << 1, 0.5, 2, 1;
    full(14, make<ChLineBSpline>(2, points, &knots), true);
    full(15, make<ChLineNurbs>(2, points, &knots, &weights), true);
    // Closed lines are only archived; geometry() would reopen them.
    ChLineBSpline spline(2, points, nullptr);
    spline.SetClosed(true);
    save(file, "closed-bspline", spline, "geometry");
    ChLineNurbs nurbs(2, points, &knots, &weights);
    nurbs.SetClosed(true);
    save(file, "closed-nurbs", nurbs, "geometry");
    ChLinePath loop(*path);
    loop.SetClosed(true);
    loop.SetComplexity(2);
    save(file, "closed-path", loop, "geometry");
    ChTriangleMeshConnected mesh;
    mesh.AddTriangle(ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0));
    mesh.AddTriangle(ChVector3d(0, 0, 0), ChVector3d(0, 0, 1), ChVector3d(1, 0, 0));
    save(file, "mesh", mesh, "geometry");
    ChAABB box({1, 2, 3}, {4, 5.5, 6});
    save(file, "aabb", box, "geometry");
    ChIntAABB grid(ChVector3i(-1, 2, 3), ChVector3i(4, 5, 6));
    save(file, "int-aabb", grid, "geometry");
    // The default arc: its origin is CSYSNULL, with a zero quaternion.
    ChLineArc arc;
    save(file, "arc-default", arc, "geometry");
}
void cams(std::ofstream& file) {
    std::vector<std::shared_ptr<ChLineCam>> list = {
        make<ChLineCamTranslatingInline>(2, 0.25), make<ChLineCamTranslatingOffset>(2, 0.25, -0.375),
        make<ChLineCamTranslatingFlat>(2), make<ChLineCamOscillatingRoller>(0.25, 1.5, 3, 0.75),
        make<ChLineCamOscillatingFlat>(0.375, 3, 0.75)};
    int k = 0;
    for (auto& cam : list) {
        cam->SetOrigin({0.5, -1.25});
        cam->SetPhase(0.3125);
        cam->SetNegative(k == 0 || k == 3);
        cam->SetInternal(k == 1);
        cam->SetComplexity(45);
        cam->SetClosed(false);
        cam->SetMotionLaw(make<ChFunctionSine>(0.125, 0.5, 0.375, 0.0625));
        auto o = cam->GetOrigin();
        std::cout << 1 << ',' << int(cam->GetFollowerType()) << ',' << cam->GetBaseRadius() << ',' << o.x() << ',' << o.y()
                  << ',' << cam->GetPhase() << ',' << cam->IsNegative() << ',' << cam->IsInternal() << ','
                  << cam->GetComplexity() << ',' << cam->IsClosed();
        put(cam->Evaluate(0.3));
        std::string name = "cam" + std::to_string(k++);
        if (auto c = std::dynamic_pointer_cast<ChLineCamTranslatingInline>(cam)) save(file, name, *c, "geometry");
        if (auto c = std::dynamic_pointer_cast<ChLineCamTranslatingOffset>(cam)) save(file, name, *c, "geometry");
        if (auto c = std::dynamic_pointer_cast<ChLineCamTranslatingFlat>(cam)) save(file, name, *c, "geometry");
        if (auto c = std::dynamic_pointer_cast<ChLineCamOscillatingRoller>(cam)) save(file, name, *c, "geometry");
        if (auto c = std::dynamic_pointer_cast<ChLineCamOscillatingFlat>(cam)) save(file, name, *c, "geometry");
        auto law = make<ChFunctionSequence>();
        law->InsertFunct(make<ChFunctionConst>(1), 3, 0.5);
        law->InsertFunct(make<ChFunctionConst>(1), 4, 2);
        cam->SetMotionLaw(law);
        for (double u : {0., 0.2, 0.6, 1.}) std::cout << ',' << cam->GetWeight(u);
        std::cout << '\n';
    }
}
void shapes(std::ofstream& file) {
    auto nsc = make<ChContactMaterialNSC>();
    nsc->SetFriction(0.75f);
    nsc->SetCompliance(0.125f);
    auto smc = make<ChContactMaterialSMC>();
    smc->SetYoungModulus(3e6f);
    smc->SetPoissonRatio(0.25f);
    ChVector3d a(1, 2, 3), b(-4, 5, 6), c(7, 8, 10);
    auto one = [&](const char* name, auto shape) { save(file, name, *shape, "shape"); };
    one("sphere", make<ChCollisionShapeSphere>(nsc, 0.3));
    one("sphere-empty", make<ChCollisionShapeSphere>());
    one("ellipsoid", make<ChCollisionShapeEllipsoid>(smc, 1, 2, 3));
    one("box", make<ChCollisionShapeBox>(nsc, 1, 2, 3));
    one("rounded-box", make<ChCollisionShapeRoundedBox>(nsc, 1, 2, 3, 0.125));
    one("cylinder", make<ChCollisionShapeCylinder>(nsc, 0.25, 1.5));
    one("rounded-cylinder", make<ChCollisionShapeRoundedCylinder>(nsc, 0.75, 2, 0.125));
    one("capsule", make<ChCollisionShapeCapsule>(nsc, 0.25, 1.5));
    one("cone", make<ChCollisionShapeCone>(nsc, 0.25, 1.5));
    one("hull", make<ChCollisionShapeConvexHull>(nsc, std::vector<ChVector3d>{a, b, c, VNULL}));
    auto mesh = make<ChTriangleMeshConnected>();
    mesh->AddTriangle(a, b, c);
    auto mesh_shape = make<ChCollisionShapeTriangleMesh>(nsc, mesh, true, false, 0.0625);
    mesh_shape->SetMutable(true);
    one("mesh", mesh_shape);
    one("mesh-empty", make<ChCollisionShapeTriangleMesh>());
    one("barrel", make<ChCollisionShapeBarrel>(nsc, -1, 1, 2, 0.5, 0.25));
    one("point", make<ChCollisionShapePoint>(nsc, a, 0.0625));
    one("segment", make<ChCollisionShapeSegment>(nsc, &a, &b, true, false, 0.125));
    one("triangle", make<ChCollisionShapeTriangle>(nsc, a, b, c));
    one("connected-triangle", make<ChCollisionShapeConnectedTriangle>(nsc, &a, &b, &c, nullptr, &a, nullptr, true, true, false, true, false, true, 0.125));
    auto path = make<ChLinePath>();
    path->AddSubLine(make<ChLineSegment>(VNULL, ChVector3d(1, 0, 0)), 1);
    path->AddSubLine(make<ChLineArc>(ChCoordsysd({1, 1, 0}), 1, -1.5, 0.25, true), 0.5);
    one("path", make<ChCollisionShapePath2D>(nsc, path, 0.0625));
    one("path-empty", make<ChCollisionShapePath2D>());
    one("segment2d", make<ChCollisionShapeSegment2D>(nsc, ChLineSegment(a, b), 0.0625));
    one("arc2d", make<ChCollisionShapeArc2D>(nsc, ChLineArc(ChCoordsysd({1, 1, 0}), 1, -1.5, 0.25, true), 0.0625));
    one("arc2d-empty", make<ChCollisionShapeArc2D>());
    one("tetrahedron", make<ChCollisionShape>(ChCollisionShape::Type::TETRAHEDRON, nsc));
    ChCollisionModel model;
    save(file, "model-empty", model, "model");
    model.SetEnvelope(0.0625f);
    model.SetSafeMargin(0.03125f);
    model.SetFamily(3);
    model.DisallowCollisionsWith(5);
    model.AddShape(make<ChCollisionShapeSphere>(nsc, 0.3), ChFramed({1, 2, 3}, QuatFromAngleX(0.3)));
    model.AddShape(make<ChCollisionShapeBox>(nsc, 1, 2, 3));
    model.AddShape(make<ChCollisionShapePath2D>(smc, path, 0.0625), ChFramed({0, 1, 0}));
    model.AddShape(make<ChCollisionShapeSphere>(), ChFramed({0, 0, 1}));
    save(file, "model", model, "model");
    // One shape, one mesh and one path used twice: the archive writes the
    // second use as a reference.
    ChCollisionModel shared;
    auto sphere = make<ChCollisionShapeSphere>(nsc, 0.5);
    shared.AddShape(sphere);
    shared.AddShape(sphere, ChFramed({1, 0, 0}));
    shared.AddShape(make<ChCollisionShapeTriangleMesh>(nsc, mesh, true, false, 0.0625));
    shared.AddShape(make<ChCollisionShapeTriangleMesh>(smc, mesh, false, true, 0.125), ChFramed({0, 1, 0}));
    shared.AddShape(make<ChCollisionShapePath2D>(nsc, path, 0.0625));
    shared.AddShape(make<ChCollisionShapePath2D>(nsc, path, 0.125), ChFramed({0, 0, 1}));
    save(file, "model-shared", shared, "model");
}
int main(int, char** argv) {
    std::cout << std::setprecision(17);
    std::string out = argv[1];
    std::ofstream geometry_file(out + "/geometry-archive.txt"), collision_file(out + "/collision-archive.txt");
    geometries(geometry_file);
    cams(geometry_file);
    property<ChPropertyScalar>(0, 1.5, 2.5, [](double x) { std::cout << ',' << x; });
    property<ChPropertyVector>(1, ChVector3d(1, 2, 3), ChVector3d(4, 5, 6), [](const ChVector3d& v) { put(v); });
    property<ChPropertyQuaternion>(2, ChQuaterniond(1, 2, 3, 4), ChQuaterniond(5, 6, 7, 8),
                                   [](const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); });
    property<ChPropertyColor>(3, ChColor(0.5f, 0.25f, 0), ChColor(0, 0.125f, 1),
                              [](const ChColor& c) { std::cout << ',' << c.R << ',' << c.G << ',' << c.B; });
    for (bool rational : {false, true})
        for (double u : {0., 0.25, 0.5, 1.25, 2.})
            for (double v : {-1., 0.125, 0.5}) bases(rational, u, v);
    shapes(collision_file);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/geometry-any.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/geometry-any"
"$out/geometry-any" "$out" > "$out/geometry-any.csv"
