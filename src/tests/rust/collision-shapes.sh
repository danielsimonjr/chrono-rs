#!/usr/bin/env bash
# Linux, C++17 and a configured, built Chrono (Chrono_core).
#   bash collision-shapes.sh /path/to/chrono-build /path/to/output
#
# The ChCollisionShape classes (src/chrono/collision/ChCollisionShape*.h):
# every constructor whose fields C++ initializes, the type, material and
# contact method, the mutable flag, the parent link, GetBoundingBox and each
# class's getters. One row per shape: row, type code, has material, contact
# method (-1 none, 0 NSC, 1 SMC), mutable before and after SetMutable(true),
# has parent after SetParentShape (the previous row's shape, none on row 0),
# bounding box min xyz and max xyz, then ten getter values (zeros past the
# class's getters; see the comment of each block).
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/collision-shapes.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include <iomanip>
#include <iostream>
#include <vector>
using namespace chrono;
std::shared_ptr<ChCollisionShape> previous;
int row_index = 0;
void row(std::shared_ptr<ChCollisionShape> s, std::vector<double> values) {
    values.resize(10, 0.);
    auto m = s->GetMaterial();
    int method = m ? int(s->GetContactMethod()) : -1;
    bool before = s->IsMutable();
    s->SetMutable(true);
    if (previous)
        s->SetParentShape(previous);
    auto b = s->GetBoundingBox();
    std::cout << row_index++ << ',' << int(s->GetType()) << ',' << (m != nullptr) << ',' << method << ',' << before
              << ',' << s->IsMutable() << ',' << (s->GetParentShape() != nullptr);
    for (double x : {b.min.x(), b.min.y(), b.min.z(), b.max.x(), b.max.y(), b.max.z()})
        std::cout << ',' << x;
    for (double x : values)
        std::cout << ',' << x;
    std::cout << '\n';
    previous = s;
}
template <class T, class... A> std::shared_ptr<T> make(A&&... a) { return chrono_types::make_shared<T>(std::forward<A>(a)...); }
std::vector<double> v3(const ChVector3d& a) { return {a.x(), a.y(), a.z()}; }
std::vector<double> cat(std::vector<double> a, const std::vector<double>& b) { a.insert(a.end(), b.begin(), b.end()); return a; }
int main() {
    std::cout << std::setprecision(17);
    auto nsc = make<ChContactMaterialNSC>();
    auto smc = make<ChContactMaterialSMC>();
    // Sphere: radius.
    for (auto s : {make<ChCollisionShapeSphere>(), make<ChCollisionShapeSphere>(nsc, 0.3), make<ChCollisionShapeSphere>(smc, ChSphere(0.4))})
        row(s, {s->GetRadius()});
    // Ellipsoid: semiaxes, axes.
    for (auto s : {make<ChCollisionShapeEllipsoid>(), make<ChCollisionShapeEllipsoid>(nsc, 1., 2., 3.),
                   make<ChCollisionShapeEllipsoid>(smc, ChVector3d(0.5, 0.25, 4.)), make<ChCollisionShapeEllipsoid>(nsc, ChEllipsoid(0.1, 0.2, 0.3))})
        row(s, cat(v3(s->GetSemiaxes()), v3(s->GetAxes())));
    // Box: half lengths, lengths.
    for (auto s : {make<ChCollisionShapeBox>(), make<ChCollisionShapeBox>(nsc, 1., 2., 3.),
                   make<ChCollisionShapeBox>(smc, ChVector3d(0.5, 0.25, 4.)), make<ChCollisionShapeBox>(nsc, ChBox(0.1, 0.2, 0.3))})
        row(s, cat(v3(s->GetHalflengths()), v3(s->GetLengths())));
    // Rounded box: half lengths, lengths, sweep radius.
    for (auto s : {make<ChCollisionShapeRoundedBox>(), make<ChCollisionShapeRoundedBox>(nsc, 1., 2., 3., 0.1),
                   make<ChCollisionShapeRoundedBox>(smc, ChVector3d(0.5, 0.25, 4.), 0.05),
                   make<ChCollisionShapeRoundedBox>(nsc, ChRoundedBox(ChVector3d(0.1, 0.2, 0.3), 0.01))})
        row(s, cat(cat(v3(s->GetHalflengths()), v3(s->GetLengths())), {s->GetSweepRadius()}));
    // Cylinder: radius, height.
    for (auto s : {make<ChCollisionShapeCylinder>(), make<ChCollisionShapeCylinder>(nsc, 0.5, 2.), make<ChCollisionShapeCylinder>(smc, ChCylinder(0.25, 3.))})
        row(s, {s->GetRadius(), s->GetHeight()});
    // Rounded cylinder: radius, height, sweep radius.
    for (auto s : {make<ChCollisionShapeRoundedCylinder>(), make<ChCollisionShapeRoundedCylinder>(nsc, 0.5, 2., 0.1),
                   make<ChCollisionShapeRoundedCylinder>(smc, ChRoundedCylinder(0.25, 3., 0.05))})
        row(s, {s->GetRadius(), s->GetHeight(), s->GetSweepRadius()});
    // Capsule: radius, height, length.
    for (auto s : {make<ChCollisionShapeCapsule>(), make<ChCollisionShapeCapsule>(nsc, 0.5, 2.), make<ChCollisionShapeCapsule>(smc, ChCapsule(0.25, 3.))})
        row(s, {s->GetRadius(), s->GetHeight(), s->GetLength()});
    // Cone: radius, height.
    for (auto s : {make<ChCollisionShapeCone>(), make<ChCollisionShapeCone>(nsc, 0.5, 2.), make<ChCollisionShapeCone>(smc, ChCone(0.25, 3.))})
        row(s, {s->GetRadius(), s->GetHeight()});
    // Convex hull: point count, first point.
    {
        auto e = make<ChCollisionShapeConvexHull>();
        row(e, {0.});
        std::vector<ChVector3d> p = {{1, 2, 3}, {-1, 0.5, 2}, {0, -4, 1}, {0.25, 0, -2}};
        auto s = make<ChCollisionShapeConvexHull>(nsc, p);
        row(s, cat({double(s->GetPoints().size())}, v3(s->GetPoints()[0])));
    }
    // Triangle mesh: static, convex, radius, face count.
    {
        auto mesh = make<ChTriangleMeshConnected>();
        mesh->AddTriangle(ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 2, 0.5));
        mesh->AddTriangle(ChVector3d(1, 0, 0), ChVector3d(1, 2, -0.5), ChVector3d(0, 2, 0.5));
        for (auto s : {make<ChCollisionShapeTriangleMesh>(nsc, mesh, true, false, 0.01), make<ChCollisionShapeTriangleMesh>(smc, mesh, false, true)})
            row(s, {double(s->IsStatic()), double(s->IsConvex()), s->GetRadius(), double(s->GetMesh()->GetNumTriangles())});
    }
    // Barrel: Y_low, Y_high, axis_vert, axis_hor, R_offset.
    for (auto s : {make<ChCollisionShapeBarrel>(nsc, -0.2, 0.3, 0.8, 1.2, 0.1), make<ChCollisionShapeBarrel>(smc, -0.5, 0.1, 0.4, 0.6, 0.05)})
        row(s, {s->Y_low, s->Y_high, s->axis_vert, s->axis_hor, s->R_offset});
    // Point: point, radius.
    for (auto s : {make<ChCollisionShapePoint>(), make<ChCollisionShapePoint>(nsc, ChVector3d(1, -2, 0.5), 0.05)})
        row(s, cat(v3(s->GetPoint()), {s->GetRadius()}));
    // Segment: P1, P2, ownsP1, ownsP2, radius (the points live in the caller).
    ChVector3d a(0.5, 1, -1), b(2, -1, 3);
    {
        auto s = make<ChCollisionShapeSegment>(smc, &a, &b, true, false, 0.02);
        row(s, cat(cat(v3(*s->P1), v3(*s->P2)), {double(s->ownsP1), double(s->ownsP2), s->radius}));
    }
    // Triangle: the three vertices.
    for (auto s : {make<ChCollisionShapeTriangle>(), make<ChCollisionShapeTriangle>(nsc, ChVector3d(0, 0, 1), ChVector3d(2, -1, 0), ChVector3d(-1, 3, 2)),
                   make<ChCollisionShapeTriangle>(smc, ChTriangle(ChVector3d(1, 1, 1), ChVector3d(1, 2, 1), ChVector3d(3, 1, -1)))}) {
        auto& t = s->GetGeometry();
        row(s, cat(cat(v3(t.p1), v3(t.p2)), v3(t.p3)));
    }
    // Connected triangle: ownsV1..3, ownsE1..3, sradius, neighbor present at edges 1..3.
    ChVector3d v1(0, 0, 0), v2(1, 0, 0.5), v3_(0, 2, -0.5), e2(2, 2, 0);
    {
        auto s = make<ChCollisionShapeConnectedTriangle>(nsc, &v1, &v2, &v3_, nullptr, &e2, nullptr, true, false, true, false, true, true, 0.005);
        row(s, {double(s->ownsV1), double(s->ownsV2), double(s->ownsV3), double(s->ownsE1), double(s->ownsE2), double(s->ownsE3), s->sradius,
                double(s->eP1 != nullptr), double(s->eP2 != nullptr), double(s->eP3 != nullptr)});
    }
    // Path 2D: sweep radius, sub-line count.
    {
        auto path = make<ChLinePath>();
        path->AddSubLine(make<ChLineSegment>(ChVector3d(0, 0, 0), ChVector3d(1, 0, 0)));
        path->AddSubLine(make<ChLineArc>(ChCoordsysd(ChVector3d(1, 0.5, 0)), 0.5, -CH_PI_2, CH_PI_2, true));
        for (auto s : {make<ChCollisionShapePath2D>(nsc, path), make<ChCollisionShapePath2D>(smc, path, 0.02)})
            row(s, {s->GetSweepRadius(), double(s->GetGeometry()->GetSubLinesCount())});
    }
    // Segment 2D: sweep radius, A, B.
    {
        auto s = make<ChCollisionShapeSegment2D>(nsc, ChLineSegment(ChVector3d(0, 1, 0), ChVector3d(2, 1, 0)), 0.01);
        row(s, cat(cat({s->GetSweepRadius()}, v3(s->GetGeometry().pA)), v3(s->GetGeometry().pB)));
    }
    // Arc 2D: sweep radius, radius, angle1, angle2, counterclockwise, origin.
    {
        auto s = make<ChCollisionShapeArc2D>(smc, ChLineArc(ChCoordsysd(ChVector3d(1, 2, 0)), 0.75, 0.5, 2.5, true), 0.03);
        auto& g = s->GetGeometry();
        row(s, cat({s->GetSweepRadius(), g.radius, g.angle1, g.angle2, double(g.counterclockwise)}, v3(g.origin.pos)));
    }
    // Base shapes.
    row(make<ChCollisionShape>(ChCollisionShape::Type::TETRAHEDRON, nsc), {});
    row(make<ChCollisionShape>(), {});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/collision-shapes.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/collision-shapes"
"$out/collision-shapes" > "$out/collision-shapes.csv"
