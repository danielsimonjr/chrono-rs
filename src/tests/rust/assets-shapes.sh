#!/usr/bin/env bash
# Usage: bash assets-shapes.sh BUILD OUT (shared Chrono_core)
# GetBoundingBox, getters and GetTypeAsString of the primitive visual shapes.
# cpp.csv rows, without header:
#   0,type,bbox min xyz,bbox max xyz,getters...   one shape (type: ChVisualShape::Type value)
#   1,type,codes...                                GetTypeAsString(type) as character codes
#   2,mutable,double faced,materials,bbox min x    defaults of a visual shape
#   3,first report,second report,other backend     ReportUnsupported once per type and back-end
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChVisualShapeBarrel.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCapsule.h"
#include "chrono/assets/ChVisualShapeCone.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeEllipsoid.h"
#include "chrono/assets/ChVisualShapeRoundedBox.h"
#include "chrono/assets/ChVisualShapeRoundedCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include <iomanip>
#include <iostream>
#include <sstream>

using namespace chrono;

void shape(const ChVisualShape& s, std::initializer_list<double> getters) {
    auto b = s.GetBoundingBox();
    std::cout << "0," << static_cast<int>(s.GetType());
    for (double v : {b.min.x(), b.min.y(), b.min.z(), b.max.x(), b.max.y(), b.max.z()})
        std::cout << ',' << v;
    for (double v : getters)
        std::cout << ',' << v;
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChVisualShapeBox box(0.4, 1.5, 2.25);
    auto bl = box.GetLengths();
    auto bh = box.GetHalflengths();
    shape(box, {bl.x(), bl.y(), bl.z(), bh.x(), bh.y(), bh.z()});
    ChVisualShapeSphere sphere(0.7);
    shape(sphere, {sphere.GetRadius()});
    ChVisualShapeEllipsoid ell(0.3, 1.25, 2.);
    auto es = ell.GetSemiaxes();
    auto ea = ell.GetAxes();
    shape(ell, {es.x(), es.y(), es.z(), ea.x(), ea.y(), ea.z()});
    ChVisualShapeCylinder cyl(0.6, 1.8);
    shape(cyl, {cyl.GetRadius(), cyl.GetHeight()});
    ChVisualShapeCapsule cap(0.35, 1.1);
    shape(cap, {cap.GetRadius(), cap.GetHeight(), cap.GetLength()});
    ChVisualShapeCone cone(0.9, 2.6);
    shape(cone, {cone.GetRadius(), cone.GetHeight()});
    ChVisualShapeRoundedBox rb(1.2, 0.8, 2.4, 0.15);
    auto rl = rb.GetLengths();
    auto rh = rb.GetHalflengths();
    shape(rb, {rl.x(), rl.y(), rl.z(), rh.x(), rh.y(), rh.z(), rb.GetSphereRadius()});
    ChVisualShapeRoundedCylinder rc(0.5, 1.4, 0.1);
    shape(rc, {rc.GetRadius(), rc.GetHeight(), rc.GetSphereRadius()});
    ChVisualShapeBarrel bar(-0.4, 0.9, 0.7, 0.5, 0.2);
    shape(bar, {bar.GetHlow(), bar.GetHsup(), bar.GetRvert(), bar.GetRhor(), bar.GetRoffset()});
    ChVisualShapeBarrel bar2(-1.2, 1.3, 0.7, 0.5, 0.2);
    shape(bar2, {bar2.GetHlow(), bar2.GetHsup(), bar2.GetRvert(), bar2.GetRhor(), bar2.GetRoffset()});
    for (int t = 0; t <= 16; t++) {
        auto name = ChVisualShape::GetTypeAsString(static_cast<ChVisualShape::Type>(t));
        std::cout << "1," << t;
        for (unsigned char ch : name)
            std::cout << ',' << static_cast<int>(ch);
        std::cout << '\n';
    }
    ChVisualShapeSphere fresh(1.);
    std::cout << "2," << fresh.IsMutable() << ',' << fresh.IsDoubleFaced() << ',' << fresh.GetNumMaterials() << '\n';
    // ReportUnsupported writes its warning to std::cerr once per pair.
    auto report = [](ChVisualShape::Type type, const std::string& backend) {
        std::stringstream sink;
        auto old = std::cerr.rdbuf(sink.rdbuf());
        ChVisualShape::ReportUnsupported(type, backend);
        std::cerr.rdbuf(old);
        return sink.str().empty() ? 0 : 1;
    };
    std::cout << "3," << report(ChVisualShape::Type::SURFACE, "VSG") << ',' << report(ChVisualShape::Type::SURFACE, "VSG")
              << ',' << report(ChVisualShape::Type::SURFACE, "Irrlicht") << '\n';
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
