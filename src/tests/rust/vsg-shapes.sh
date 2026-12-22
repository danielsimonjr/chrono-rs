#!/usr/bin/env bash
# Usage: bash src/tests/rust/vsg-shapes.sh BUILD OUT
# Compiles the vertex buffer code of chrono_vsg/utils/ChShapeBuilderVSG.cpp and
# createEllipticalMesh of chrono_irrlicht/ChIrrMeshTools.cpp without a Vulkan or Irrlicht
# installation: small array types stand in for the containers of both libraries.
# Headerless cpp.csv: shape, kind (0 vertex, 1 triangle), then position, normal, texture
# coordinates of a vertex or the three indices of a triangle.
# Shapes: 0 box, 1 die, 2 sphere, 3 cylinder, 4 cone, 5 capsule of radius 1 and length 2 (all
# with 24 divisions), 6 and 7 rounded boxes, 8 and 9 rounded cylinders, 10 to 13 barrels.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# std::sort leaves the order of equal texture rectangles open. A stable sort fixes it.
tr -d '\r' < "$root/src/chrono_vsg/utils/ChShapeBuilderVSG.cpp" \
    | sed -n '/^ShapeBuilder::BoxShapeData::BoxShapeData/,/^}  \/\/ namespace vsg3d$/p' \
    | sed -e 's/std::sort(order/std::stable_sort(order/' -e '/^}  \/\/ namespace vsg3d$/d' > "$out/shapes.inc"
tr -d '\r' < "$root/src/chrono_irrlicht/ChIrrMeshTools.cpp" \
    | sed -n '/^createEllipticalMesh(\|^IMesh\* createEllipticalMesh(/,/^}/p' \
    | sed -e '1s/^createEllipticalMesh/SMeshBuffer* createEllipticalMesh/' -e '1s/^IMesh/SMeshBuffer/' \
        -e '/BoundingBox/,$d' > "$out/barrel.inc"
printf '    return buffer;\n}\n' >> "$out/barrel.inc"
cat > "$out/shapes.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include "chrono/core/ChVector2.h"
#include "chrono/core/ChVector3.h"
#include "chrono/utils/ChConstants.h"

namespace vsg {
template <class T> using ref_ptr = std::shared_ptr<T>;
struct vec2 { float x, y; vec2(double a = 0, double b = 0) : x((float)a), y((float)b) {} };
struct vec3 {
    float x, y, z;
    vec3(double a = 0, double b = 0, double c = 0) : x((float)a), y((float)b), z((float)c) {}
    float operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
};
struct vec2CH : vec2 { vec2CH(const chrono::ChVector2d& v) : vec2(v.x(), v.y()) {} };
struct vec3CH : vec3 {
    vec3CH(const chrono::ChVector3d& v) : vec3(v.x(), v.y(), v.z()) {}
    vec3CH(const chrono::ChVector3f& v) : vec3(v.x(), v.y(), v.z()) {}
};
template <class T> struct Array {
    std::vector<T> data;
    static ref_ptr<Array> create(std::initializer_list<T> v) { return std::make_shared<Array>(Array{v}); }
    static ref_ptr<Array> create(size_t n) { return std::make_shared<Array>(Array{std::vector<T>(n)}); }
    void set(size_t i, const T& v) { data.at(i) = v; }
    const T& at(size_t i) const { return data.at(i); }
    size_t size() const { return data.size(); }
};
using vec2Array = Array<vec2>;
using vec3Array = Array<vec3>;
using ushortArray = Array<unsigned short>;
}  // namespace vsg

namespace chrono {
struct ShapeBuilder {
    struct ShapeData {
        vsg::ref_ptr<vsg::vec3Array> vertices, normals;
        vsg::ref_ptr<vsg::vec2Array> texcoords;
        vsg::ref_ptr<vsg::ushortArray> indices;
    };
    struct BoxShapeData : ShapeData { BoxShapeData(); };
    struct DieShapeData : ShapeData { DieShapeData(); };
    struct SphereShapeData : ShapeData { SphereShapeData(int); };
    struct CylinderShapeData : ShapeData { CylinderShapeData(int); };
    struct ConeShapeData : ShapeData { ConeShapeData(int); };
    struct CapsuleShapeData : ShapeData { CapsuleShapeData(int); };
    struct RoundedBoxShapeData : ShapeData { RoundedBoxShapeData(const vsg::vec3&, float, int); };
    struct RoundedCylinderShapeData : ShapeData { RoundedCylinderShapeData(float, float, float, int); };
};
#include "shapes.inc"
}  // namespace chrono

namespace irr {
using u32 = unsigned; using f32 = float; using f64 = double;
namespace core {
const float PI = 3.14159265359f;
const double RECIPROCAL_PI64 = 1.0 / 3.1415926535897932384626433832795028841971693993751;
inline double clamp(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }
struct vector3df {
    float X, Y, Z;
    vector3df(float x = 0, float y = 0, float z = 0) : X(x), Y(y), Z(z) {}
    void set(float x, float y, float z) { X = x; Y = y; Z = z; }
    // As in Irrlicht: the reciprocal square root of the squared length in double precision.
    void normalize() {
        double n = X * X + Y * Y + Z * Z;
        if (n == 0) return;
        n = 1 / std::sqrt(n);
        X = (float)(X * n); Y = (float)(Y * n); Z = (float)(Z * n);
    }
    vector3df& operator+=(const vector3df& o) { X += o.X; Y += o.Y; Z += o.Z; return *this; }
};
struct vector2df { float X = 0, Y = 0; };
}  // namespace core
namespace video {
struct SColor { SColor(int, int, int, int) {} };
struct S3DVertex {
    core::vector3df Pos, Normal; core::vector2df TCoords;
    S3DVertex() {}
    S3DVertex(float x, float y, float z, float a, float b, float c, SColor, float u, float v)
        : Pos(x, y, z), Normal(a, b, c) { TCoords.X = u; TCoords.Y = v; }
};
}  // namespace video
}  // namespace irr
using namespace irr;
template <class T> struct List : std::vector<T> { void set_used(size_t n) { this->resize(n); } };
struct SMeshBuffer {
    List<video::S3DVertex> Vertices; List<unsigned> Indices;
};
#include "barrel.inc"

void Row(int shape, const float* v, int n) {
    std::cout << shape << ",0";
    for (int i = 0; i < n; i++) std::cout << ',' << v[i];
    std::cout << '\n';
}
void Write(int shape, const chrono::ShapeBuilder::ShapeData& d) {
    for (size_t i = 0; i < d.vertices->size(); i++) {
        auto p = d.vertices->at(i), n = d.normals->at(i); auto t = d.texcoords->at(i);
        float v[] = {p.x, p.y, p.z, n.x, n.y, n.z, t.x, t.y};
        Row(shape, v, 8);
    }
    for (size_t i = 0; i < d.indices->size(); i += 3)
        std::cout << shape << ",1," << d.indices->at(i) << ',' << d.indices->at(i + 1) << ',' << d.indices->at(i + 2) << '\n';
}
void Write(int shape, SMeshBuffer* m) {
    for (const auto& a : m->Vertices) {
        float v[] = {a.Pos.X, a.Pos.Y, a.Pos.Z, a.Normal.X, a.Normal.Y, a.Normal.Z, a.TCoords.X, a.TCoords.Y};
        Row(shape, v, 8);
    }
    auto& k = m->Indices;
    for (size_t i = 0; i < k.size(); i += 3)
        std::cout << shape << ",1," << k[i] << ',' << k[i + 1] << ',' << k[i + 2] << '\n';
}

int main() {
    using B = chrono::ShapeBuilder;
    std::cout << std::setprecision(9);
    Write(0, B::BoxShapeData());
    Write(1, B::DieShapeData());
    Write(2, B::SphereShapeData(24));
    Write(3, B::CylinderShapeData(24));
    Write(4, B::ConeShapeData(24));
    Write(5, B::CapsuleShapeData(24));
    Write(6, B::RoundedBoxShapeData(vsg::vec3(2, 1, 0.5), 0.125f, 24));
    Write(7, B::RoundedBoxShapeData(vsg::vec3(1, 1.5, 1), 0.8f, 8));
    Write(8, B::RoundedCylinderShapeData(0.75f, 2.f, 0.25f, 24));
    Write(9, B::RoundedCylinderShapeData(0.5f, 3.f, 1.f, 12));
    Write(10, createEllipticalMesh(1.f, 2.f, -1.f, 1.5f, 0.5f, 15, 8));
    Write(11, createEllipticalMesh(1.f, 2.f, -3.f, 1.f, 0.f, 15, 8));
    Write(12, createEllipticalMesh(0.5f, 1.f, -0.25f, 2.f, 0.25f, 15, 8));
    Write(13, createEllipticalMesh(1.f, 1.f, -1.f, 1.f, 0.f, 15, 8));
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DEIGEN_DONT_PARALLELIZE -I"$out" -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/shapes.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/probe"
"$out/probe" > "$out/cpp.csv"
