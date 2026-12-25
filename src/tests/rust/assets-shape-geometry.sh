#!/usr/bin/env bash
# Usage: bash assets-shape-geometry.sh BUILD OUT
# The primitive visual shapes built from their geometry objects (ChVisualShapeBox(const
# ChBox&) and the others) and GetGeometry of each, from the real classes. One line per shape
# in cpp.txt, 17 digits: the class, GetBoundingBox (min, max) of the shape, then the sizes of
# GetGeometry: box lengths; sphere radius; ellipsoid semiaxes; cylinder, capsule and cone
# radius and height; rounded box lengths and sphere radius; rounded cylinder radius, height and
# sphere radius. The line "default" repeats them for shapes of default-constructed geometry.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-shape-geometry.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCapsule.h"
#include "chrono/assets/ChVisualShapeCone.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeEllipsoid.h"
#include "chrono/assets/ChVisualShapeRoundedBox.h"
#include "chrono/assets/ChVisualShapeRoundedCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"

using namespace chrono;

static void Out(const std::string& name, const ChVisualShape& shape, std::initializer_list<double> sizes) {
    auto b = shape.GetBoundingBox();
    std::cout << name;
    for (double v : {b.min.x(), b.min.y(), b.min.z(), b.max.x(), b.max.y(), b.max.z()}) std::cout << ' ' << v;
    for (double v : sizes) std::cout << ' ' << v;
    std::cout << '\n';
}

template <class G>
static void All(const std::string& prefix, const ChBox& box, const ChSphere& sphere, const ChEllipsoid& ell,
                const ChCylinder& cyl, const ChCapsule& cap, const ChCone& cone, const ChRoundedBox& rbox,
                const ChRoundedCylinder& rcyl) {
    ChVisualShapeBox s1(box);
    auto g1 = s1.GetGeometry();
    Out(prefix + "box", s1, {g1.GetLengths().x(), g1.GetLengths().y(), g1.GetLengths().z()});
    ChVisualShapeSphere s2(sphere);
    Out(prefix + "sphere", s2, {s2.GetGeometry().GetRadius()});
    ChVisualShapeEllipsoid s3(ell);
    auto a = s3.GetGeometry().GetSemiaxes();
    Out(prefix + "ellipsoid", s3, {a.x(), a.y(), a.z()});
    ChVisualShapeCylinder s4(cyl);
    Out(prefix + "cylinder", s4, {s4.GetGeometry().GetRadius(), s4.GetGeometry().GetHeight()});
    ChVisualShapeCapsule s5(cap);
    Out(prefix + "capsule", s5, {s5.GetGeometry().GetRadius(), s5.GetGeometry().GetHeight()});
    ChVisualShapeCone s6(cone);
    Out(prefix + "cone", s6, {s6.GetGeometry().GetRadius(), s6.GetGeometry().GetHeight()});
    ChVisualShapeRoundedBox s7(rbox);
    auto l = s7.GetGeometry().GetLengths();
    Out(prefix + "roundedbox", s7, {l.x(), l.y(), l.z(), s7.GetGeometry().GetSphereRadius()});
    ChVisualShapeRoundedCylinder s8(rcyl);
    Out(prefix + "roundedcylinder", s8,
        {s8.GetGeometry().GetRadius(), s8.GetGeometry().GetHeight(), s8.GetGeometry().GetSphereRadius()});
}

int main() {
    std::cout << std::setprecision(17);
    All<int>("", ChBox(1.5, 0.25, 3), ChSphere(0.7), ChEllipsoid(1, 2.5, 0.5), ChCylinder(0.4, 1.9),
             ChCapsule(0.3, 1.1), ChCone(0.6, 1.3), ChRoundedBox(ChVector3d(2, 1, 0.5), 0.1),
             ChRoundedCylinder(0.8, 2.2, 0.15));
    All<int>("default-", ChBox(), ChSphere(), ChEllipsoid(), ChCylinder(), ChCapsule(), ChCone(), ChRoundedBox(),
             ChRoundedCylinder());
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
(cd "$root/src" && "$tmp/reference") > "$out/cpp.txt"
