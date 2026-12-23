#!/usr/bin/env bash
# Usage: bash assets-data-shapes.sh BUILD OUT (shared Chrono_core)
# ChVisualShape properties, ChVisualShapeModelFile, Line, Path and TriangleMesh.
#   Each row: step, case, values. Bounding boxes are min xyz, max xyz. Text is
#   printed as byte codes. Steps: 0 base properties, 1 materials, 2 model file,
#   3 line, 4 path, 5 triangle mesh, 6 text (case: 0 file name, 1 line name, 2 mesh name),
#   7 camera (position, aim point, up vector, angle, FOV, HV ratio, orthographic).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/assets-data-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/box.obj" <<'OBJ'
v -1.5 0.25 2
v 3 -0.75 2.5
v 0.5 4 -1.25
v 0.125 0.5 0.75
f 1 2 3
f 1 3 4
OBJ
cat > "$tmp/ascii.stl" <<'STL'
solid wedge
facet normal 0 0 1
outer loop
vertex 0 0 0
vertex 2 0 0
vertex 0 3 0.5
endloop
endfacet
facet normal 0 1 0
outer loop
vertex 0 0 0
vertex 0 3 0.5
vertex -1 0 4
endloop
endfacet
endsolid wedge
STL
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChCamera.h"
#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapePath.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace chrono;

void box(const ChAABB& b) {
    for (double v : {b.min.x(), b.min.y(), b.min.z(), b.max.x(), b.max.y(), b.max.z()})
        std::cout << ',' << v;
}

void text(int which, const std::string& s) {
    std::cout << "6," << which;
    for (unsigned char b : s)
        std::cout << ',' << (int)b;
    std::cout << '\n';
}

// Binary STL: 80 byte header, triangle count, then normal, three vertices and
// an attribute word per triangle.
void write_stl(const std::string& path) {
    std::ofstream f(path, std::ios::binary);
    char header[80] = {};
    f.write(header, 80);
    uint32_t n = 2;
    f.write(reinterpret_cast<const char*>(&n), 4);
    const float tri[2][12] = {{0, 0, 1, 0, 0, 0, 2, 0, 0, 0, 3, 0.5f}, {0, 1, 0, 0, 0, 0, 0, 3, 0.5f, -1, 0.25f, 4}};
    for (auto& t : tri) {
        f.write(reinterpret_cast<const char*>(t), 48);
        uint16_t attribute = 0;
        f.write(reinterpret_cast<const char*>(&attribute), 2);
    }
}

int main(int argc, char** argv) {
    std::string dir = argv[1];
    write_stl(dir + "/wedge.stl");
    std::cout << std::setprecision(17);
    ChVisualShapeBox shape(1, 2, 3);
    std::cout << "0,0," << shape.IsVisible() << ',' << shape.IsMutable() << ',' << shape.IsDoubleFaced() << ','
              << shape.GetNumMaterials() << '\n';
    shape.SetMutable(true);
    shape.SetDoubleFaced(true);
    shape.SetVisible(false);
    std::cout << "0,1," << shape.IsVisible() << ',' << shape.IsMutable() << ',' << shape.IsDoubleFaced() << ','
              << shape.GetNumMaterials() << '\n';

    auto red = chrono_types::make_shared<ChVisualMaterial>();
    red->SetDiffuseColor(ChColor(0.75f, 0.25f, 0.125f));
    auto blue = chrono_types::make_shared<ChVisualMaterial>();
    blue->SetDiffuseColor(ChColor(0.1f, 0.2f, 0.9f));
    ChVisualShapeBox m(1, 1, 1);
    m.SetMaterial(3, red);  // ignored: empty list, index not 0
    std::cout << "1,0," << m.GetNumMaterials() << '\n';
    m.SetMaterial(0, red);  // first material
    std::cout << "1,1," << m.GetNumMaterials() << ',' << m.GetMaterial(0)->GetDiffuseColor().R << '\n';
    std::cout << "1,2," << m.AddMaterial(blue) << ',' << m.GetMaterials().size() << '\n';
    m.SetMaterial(5, blue);  // ignored
    m.SetMaterial(0, blue);  // replaced
    std::cout << "1,3," << m.GetNumMaterials() << ',' << m.GetMaterial(0)->GetDiffuseColor().B << ','
              << m.GetMaterial(1)->GetDiffuseColor().B << '\n';

    ChVisualShapeModelFile file;
    std::cout << "2,0," << file.GetFilename().size();
    for (double v : {file.GetScale().x(), file.GetScale().y(), file.GetScale().z()})
        std::cout << ',' << v;
    box(file.GetBoundingBox());
    std::cout << '\n';
    file.SetScale(2.5);
    std::cout << "2,1";
    for (double v : {file.GetScale().x(), file.GetScale().y(), file.GetScale().z()})
        std::cout << ',' << v;
    file.SetScale(ChVector3d(0.5, 1.5, -2));
    for (double v : {file.GetScale().x(), file.GetScale().y(), file.GetScale().z()})
        std::cout << ',' << v;
    std::cout << '\n';
    int k = 2;
    for (std::string name : {"box.obj", "wedge.stl", "box.ply", "missing.obj", "ascii.stl"}) {
        file.SetFilename(dir + "/" + name);
        std::cout << "2," << k++;
        box(file.GetBoundingBox());
        std::cout << '\n';
    }
    ChVisualShapeModelFile named("meshes/wheel.obj");
    text(0, named.GetFilename());

    ChVisualShapeLine line;
    std::cout << "3,0," << line.GetNumRenderPoints() << ',' << line.GetThickness();
    box(line.GetBoundingBox());
    std::cout << '\n';
    line.SetNumRenderPoints(64);
    line.SetThickness(2.5);
    line.SetName("guide rail");
    auto bezier = chrono_types::make_shared<ChBezierCurve>(
        std::vector<ChVector3d>{{0, 0, 0}, {4, -1, 2}, {-3, 6, 0.5}},
        std::vector<ChVector3d>{{-1, -1, -1}, {3, -2, 1}, {-3, 5, 0}},
        std::vector<ChVector3d>{{1, 1, 1}, {9, 9, 9}, {-2, 7, 1}});
    line.SetLineGeometry(chrono_types::make_shared<ChLineBezier>(bezier));
    std::cout << "3,1," << line.GetNumRenderPoints() << ',' << line.GetThickness();
    box(line.GetBoundingBox());
    std::cout << '\n';
    line.SetLineGeometry(chrono_types::make_shared<ChLineSegment>(ChVector3d(1, 2, 3), ChVector3d(4, 5, 6)));
    std::cout << "3,2";
    box(line.GetBoundingBox());
    std::cout << '\n';
    text(1, line.GetName());

    ChVisualShapePath path;
    std::cout << "4,0," << path.GetNumRenderPoints() << ',' << path.GetThickness();
    box(path.GetBoundingBox());
    std::cout << '\n';
    path.SetNumRenderPoints(17);
    path.SetThickness(0.25);
    std::cout << "4,1," << path.GetNumRenderPoints() << ',' << path.GetThickness() << '\n';

    ChVisualShapeTriangleMesh mesh;
    std::cout << "5,0," << mesh.IsWireframe() << ',' << mesh.IsBackfaceCull() << ',' << mesh.IsFixedConnectivity()
              << ',' << mesh.GetModifiedVertices().size();
    for (double v : {mesh.GetScale().x(), mesh.GetScale().y(), mesh.GetScale().z()})
        std::cout << ',' << v;
    box(mesh.GetBoundingBox());
    std::cout << '\n';
    auto trimesh = ChTriangleMeshConnected::CreateFromWavefrontFile(dir + "/box.obj", false, false);
    mesh.SetMesh(trimesh, false);
    mesh.SetWireframe(true);
    mesh.SetBackfaceCull(true);
    mesh.SetFixedConnectivity();
    mesh.SetModifiedVertices({3, 0, 2});
    mesh.SetScale(ChVector3d(2, 3, 4));
    mesh.SetName("hull");
    std::cout << "5,1," << mesh.IsWireframe() << ',' << mesh.IsBackfaceCull() << ',' << mesh.IsFixedConnectivity()
              << ',' << mesh.GetModifiedVertices().size();
    for (double v : {mesh.GetScale().x(), mesh.GetScale().y(), mesh.GetScale().z()})
        std::cout << ',' << v;
    box(mesh.GetBoundingBox());
    for (int i : mesh.GetModifiedVertices())
        std::cout << ',' << i;
    std::cout << '\n';
    text(2, mesh.GetName());

    ChCamera cam;
    auto camera = [&](int c) {
        std::cout << "7," << c;
        for (auto& v : {cam.GetPosition(), cam.GetAimPoint(), cam.GetUpVector()})
            std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        std::cout << ',' << cam.GetAngle() << ',' << cam.GetFOV() << ',' << cam.GetHVratio() << ','
                  << cam.IsOrthographic() << '\n';
    };
    camera(0);
    cam.SetPosition(ChVector3d(3, -2, 7.5));
    cam.SetAimPoint(ChVector3d(0.5, 0.25, -1));
    cam.SetUpVector(ChVector3d(0.3, 2, -0.4));
    cam.SetAngle(35);
    cam.SetFOV(1.25);
    cam.SetHVratio(16.0 / 9.0);
    cam.SetOrthographic(true);
    cam.Update();
    camera(1);
    cam.SetUpVector(ChVector3d(0, 0, 0));
    camera(2);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" > "$out/cpp.csv"
