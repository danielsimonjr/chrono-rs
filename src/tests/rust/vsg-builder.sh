#!/usr/bin/env bash
# bash vsg-builder.sh BUILD OUT   (shared Chrono_core build)
# Buffers of vsg3d::ShapeBuilder. The REAL ChShapeBuilderVSG.cpp, ChShapeBuilderVSG.h, ChDataUtilsVSG.cpp and
# ChDataUtilsVSG.h are compiled without a Vulkan installation: stand-ins for the containers and nodes of
# vulkanSceneGraph keep the arrays that each draw command gets. The shader functions only keep their settings, and
# translate, rotate and the matrix product compute nothing: no row holds a transform. One word of ChShapeBuilderVSG.cpp
# differs: std::stable_sort in place of std::sort, which leaves the order of equal texture rectangles open.
# Rows of vsg-builder.csv, C the case and D the draw of the case:
#   0 C, draws                              the draws under the transform
#   1 C, D, x y z, nx ny nz, u v, r g b a   a vertex of a triangle draw (before the shader multiplies the diffuse color)
#   2 C, D, a b c                           a triangle
#   3 C, D, x y z, r g b                    a vertex of a line draw
#   4 C, D, topology (0 list, 1 strip), width, no depth test       the state of a line draw
#   5 C, D, vertices, indices               the sizes of a triangle draw (cases 0 to 7 keep every 13th vertex and triangle)
# Cases: 0 box, 1 die, 2 sphere, 3 cylinder, 4 capsule, 5 cone (CreatePbrShape of a builder with the default divisions,
# texture scale 1), 6 rounded box, 7 rounded cylinder; 10, 11 surfaces; 20 to 23 CreateTrimeshColShape, 30 to 32
# CreateTrimeshColAvgShape, 40 to 42 CreateTrimeshPbrMatShape; 50 to 52 createFrameSymbol; 60, 61 CreateLineShape,
# 62 CreatePathShape; 70 CreateUnitSegment, 71 CreateSpringShape, 72 CreateGrid.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/vsg/nodes" "$tmp/vsg/utils" "$tmp/vsg/maths" "$tmp/vsgXchange" "$tmp/vsgImGui"
for f in vsg/nodes/DepthSorted.h vsg/utils/ComputeBounds.h vsg/utils/CoordinateSpace.h vsg/maths/mat4.h vsg/maths/vec3.h vsgXchange/all.h; do
    echo '#include <vsg/all.h>' > "$tmp/$f"
done
cat > "$tmp/vsgImGui/imgui.h" <<'CPP'
#pragma once
struct ImVec4 { float x, y, z, w; ImVec4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {} };
CPP
cat > "$tmp/vsg/all.h" <<'CPP'
#pragma once
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
enum VkPrimitiveTopology { VK_PRIMITIVE_TOPOLOGY_LINE_LIST, VK_PRIMITIVE_TOPOLOGY_LINE_STRIP };
namespace vsg {
template <class T> using ref_ptr = std::shared_ptr<T>;
struct Object { virtual ~Object() {} };
template <class Base, class Self> struct Inherit : Base {
    template <class... A> static ref_ptr<Self> create(A&&... a) { return std::make_shared<Self>(std::forward<A>(a)...); }
};
template <class T> struct t_vec2 { T x, y; t_vec2(T a = 0, T b = 0) : x(a), y(b) {} };
template <class T> struct t_vec3 {
    T x, y, z;
    t_vec3(T a = 0, T b = 0, T c = 0) : x(a), y(b), z(c) {}
    T operator[](int i) const { return i == 0 ? x : i == 1 ? y : z; }
};
template <class T> struct t_vec4 {
    T x, y, z, w;
    t_vec4(T a = 0, T b = 0, T c = 0, T d = 0) : x(a), y(b), z(c), w(d) {}
    void set(T a, T b, T c, T d) { x = a; y = b; z = c; w = d; }
};
template <class T> t_vec3<T> operator+(const t_vec3<T>& a, const t_vec3<T>& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
template <class T> t_vec3<T> operator-(const t_vec3<T>& a, const t_vec3<T>& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
template <class T> t_vec3<T> operator*(const t_vec3<T>& a, double s) { return {T(a.x * s), T(a.y * s), T(a.z * s)}; }
template <class T> T length(const t_vec3<T>& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }
using vec2 = t_vec2<float>; using vec3 = t_vec3<float>; using vec4 = t_vec4<float>;
using dvec3 = t_vec3<double>; using dvec4 = t_vec4<double>; using dsphere = dvec4;
struct dmat4 { dvec4 value[4]; };
inline dmat4 operator*(const dmat4& a, const dmat4&) { return a; }
inline dmat4 translate(double, double, double) { return {}; }
inline dmat4 rotate(double, double, double, double) { return {}; }
inline float sRGB_to_linear(float c) { return c; }
struct Data : Object {};
template <class T> struct Array : Data {
    std::vector<T> data;
    static ref_ptr<Array> create(std::initializer_list<T> v) { auto a = std::make_shared<Array>(); a->data = v; return a; }
    static ref_ptr<Array> create(size_t n, const T& v = T()) { auto a = std::make_shared<Array>(); a->data.assign(n, v); return a; }
    void set(size_t i, const T& v) { data.at(i) = v; }
    const T& at(size_t i) const { return data.at(i); }
    size_t size() const { return data.size(); }
};
using vec2Array = Array<vec2>; using vec3Array = Array<vec3>; using vec4Array = Array<vec4>;
using ushortArray = Array<uint16_t>; using uintArray = Array<uint32_t>;
using DataList = std::vector<ref_ptr<Data>>;
struct Node : Object { std::vector<ref_ptr<Node>> children; };
struct Group : Inherit<Node, Group> { void addChild(ref_ptr<Node> n) { children.push_back(n); } };
struct StateGroup : Inherit<Group, StateGroup> { int topology = 0; float width = 0; bool overlay = false; using Inherit<Group, StateGroup>::create; };
struct MatrixTransform : Inherit<Group, MatrixTransform> { dmat4 matrix; bool subgraphRequiresLocalFrustum = true; };
struct Draw : Node { DataList arrays; void assignArrays(const DataList& a) { arrays = a; } uint32_t instanceCount = 0; };
struct VertexIndexDraw : Inherit<Draw, VertexIndexDraw> { ref_ptr<Data> indices; uint32_t indexCount = 0; void assignIndices(ref_ptr<Data> d) { indices = d; } };
struct VertexDraw : Inherit<Draw, VertexDraw> { uint32_t vertexCount = 0; };
struct ComputeBounds { struct { dvec3 min, max; } bounds; };
template <class V> V visit(ref_ptr<Node>) { return {}; }
struct DepthSorted : Node {
    static ref_ptr<DepthSorted> create(int, const dsphere&, ref_ptr<Node> n) { auto d = std::make_shared<DepthSorted>(); d->children.push_back(n); return d; }
};
struct Options : Inherit<Object, Options> {};
struct CompileTraversal : Object { void compile(ref_ptr<Node>) {} };
struct ShaderSet : Object {};
struct PbrMaterialValue : Object {};
struct PhongMaterialValue : Object {};
}  // namespace vsg
CPP
cat > "$tmp/main.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/geometry/ChSurfaceNurbs.h"
#include "chrono_vsg/utils/ChShaderUtilsVSG.h"
#include "chrono_vsg/utils/ChShapeBuilderVSG.h"
using namespace chrono;
using namespace chrono::vsg3d;
namespace chrono { namespace vsg3d {
vsg::ref_ptr<vsg::ShaderSet> createPbrShaderSet(vsg::ref_ptr<const vsg::Options>, std::shared_ptr<ChVisualMaterial>) { return nullptr; }
vsg::ref_ptr<vsg::StateGroup> createLineStateGroup(vsg::ref_ptr<const vsg::Options>, VkPrimitiveTopology t, float width, bool skip) {
    auto s = std::make_shared<vsg::StateGroup>();
    s->topology = t; s->width = width; s->overlay = skip;
    return s;
}
vsg::ref_ptr<vsg::StateGroup> createPbrStateGroup(vsg::ref_ptr<const vsg::Options>, std::shared_ptr<ChVisualMaterial>, bool, bool, float) {
    return std::make_shared<vsg::StateGroup>();
}
}}  // namespace chrono::vsg3d
static std::ofstream csv;
template <class T> static const T& as(const vsg::ref_ptr<vsg::Data>& d) { return dynamic_cast<const T&>(*d); }
static std::vector<unsigned> integers(const vsg::ref_ptr<vsg::Data>& d) {
    if (auto s = std::dynamic_pointer_cast<vsg::ushortArray>(d)) return {s->data.begin(), s->data.end()};
    auto& i = as<vsg::uintArray>(d);
    return {i.data.begin(), i.data.end()};
}
static void collect(const vsg::ref_ptr<vsg::Node>& n, std::shared_ptr<vsg::StateGroup> state, int c, int& d, size_t skip) {
    if (auto s = std::dynamic_pointer_cast<vsg::StateGroup>(n)) state = s;
    if (auto v = std::dynamic_pointer_cast<vsg::VertexIndexDraw>(n)) {
        auto &p = as<vsg::vec3Array>(v->arrays.at(0)), &q = as<vsg::vec3Array>(v->arrays.at(1));
        auto& t = as<vsg::vec2Array>(v->arrays.at(2));
        auto& k = as<vsg::vec4Array>(v->arrays.at(3));
        const auto i = integers(v->indices);
        csv << "5," << c << ',' << d << ',' << p.size() << ',' << v->indexCount << '\n';
        for (size_t j = 0; j < p.size(); j += skip) {
            auto a = p.at(j), b = q.at(j); auto u = t.at(j); auto e = k.at(j);
            csv << "1," << c << ',' << d << ',' << a.x << ',' << a.y << ',' << a.z << ',' << b.x << ',' << b.y << ',' << b.z << ',' << u.x << ',' << u.y << ',' << e.x
                << ',' << e.y << ',' << e.z << ',' << e.w << '\n';
        }
        for (size_t j = 0; j < i.size(); j += 3 * skip) csv << "2," << c << ',' << d << ',' << i[j] << ',' << i[j + 1] << ',' << i[j + 2] << '\n';
        d++;
    }
    if (auto v = std::dynamic_pointer_cast<vsg::VertexDraw>(n)) {
        auto &p = as<vsg::vec3Array>(v->arrays.at(0)), &k = as<vsg::vec3Array>(v->arrays.at(1));
        csv << "4," << c << ',' << d << ',' << state->topology << ',' << state->width << ',' << state->overlay << '\n';
        for (size_t j = 0; j < v->vertexCount; j++) {
            auto a = p.at(j), e = k.at(j);
            csv << "3," << c << ',' << d << ',' << a.x << ',' << a.y << ',' << a.z << ',' << e.x << ',' << e.y << ',' << e.z << '\n';
        }
        d++;
    }
    for (auto& child : n->children) collect(child, state, c, d, skip);
}
static void write(int c, const vsg::ref_ptr<vsg::Group>& g, size_t skip = 1) {
    int d = 0;
    collect(g, nullptr, c, d, skip);
    csv << "0," << c << ',' << d << '\n';
}
// Two folded triangles, with the attributes that `parts` selects: 1 normals per vertex, 2 normal indices, 4 texture
// coordinates per vertex, 8 texture indices, 16 colors per vertex, 32 color indices, 64 materials 1, 0.
static std::shared_ptr<ChTriangleMeshConnected> patch(int parts) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    m->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0.25}, {0, 1, 0}, {1, 1, 0.75}};
    m->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
    if (parts & 1) m->GetCoordsNormals() = {{0, 0, 1}, {0, 1, 0}, {1, 0, 0}, {0, 0.6, 0.8}};
    if (parts & 2) m->GetIndicesNormals() = {{3, 1, 0}, {2, 2, 1}};
    if (parts & 4) m->GetCoordsUV() = {{0, 0.125}, {1, 0.25}, {0.5, 0.75}, {-1, 2}};
    if (parts & 8) m->GetIndicesUV() = {{2, 0, 1}, {3, 1, 0}};
    if (parts & 16) m->GetCoordsColors() = {{1, 0, 0}, {0, 0.5f, 0}, {0, 0, 0.25f}, {0.1f, 0.2f, 0.3f}};
    if (parts & 32) m->GetIndicesColors() = {{1, 1, 0}, {3, 2, 0}};
    if (parts & 64) m->GetIndicesMaterials() = {1, 0};
    return m;
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(9);
    using T = ChVisualShape::Type;
    ShapeBuilder b(vsg::Options::create());
    auto material = chrono_types::make_shared<ChVisualMaterial>();
    auto tr = [] { return vsg::MatrixTransform::create(); };
    // Cases 0 to 7: the default divisions. Cases 80 to 87: 10 divisions.
    ShapeBuilder coarse(vsg::Options::create(), 10);
    for (auto [first, s] : {std::pair<int, ShapeBuilder*>{0, &b}, {80, &coarse}}) {
        int c = first;
        for (auto t : {T::BOX, T::DIE, T::SPHERE, T::CYLINDER, T::CAPSULE, T::CONE}) write(c++, s->CreatePbrShape(t, material, tr()), 13);
        write(c++, s->CreatePbrRoundedShape(T::ROUNDEDBOX, material, tr(), {2, 1, 0.5}, 0.125), 13);
        write(c++, s->CreatePbrRoundedShape(T::ROUNDEDCYL, material, tr(), {0.75, 0.75, 2}, 0.25), 13);
    }
    // A biquadratic by linear patch.
    ChMatrixDynamic<ChVector3d> points(3, 2);
    points(0, 0) = {0, 0, 0}; points(1, 0) = {1, 0, 0.5}; points(2, 0) = {2, 0.25, 0};
    points(0, 1) = {0, 1, 0.25}; points(1, 1) = {1, 1.5, 1}; points(2, 1) = {2.5, 1, -0.5};
    auto surface = chrono_types::make_shared<ChSurfaceNurbs>(2, 1, points);
    write(10, b.CreatePbrSurfaceShape(surface, material, tr(), 1, 1));
    write(11, b.CreatePbrSurfaceShape(surface, material, tr(), 3, 2));
    const ChColor base(0.3f, 0.6f, 0.9f);
    write(20, b.CreateTrimeshColShape(patch(0), tr(), base, 1));
    write(21, b.CreateTrimeshColShape(patch(1 + 2 + 4 + 8 + 16 + 32), tr(), base, 1));
    write(22, b.CreateTrimeshColShape(patch(1 + 4 + 16), tr(), base, 0.5f));
    write(23, b.CreateTrimeshColShape(patch(1 + 2 + 4 + 16 + 32), tr(), base, 1));
    write(30, b.CreateTrimeshColAvgShape(patch(0), tr(), base));
    write(31, b.CreateTrimeshColAvgShape(patch(1 + 4 + 16), tr(), base));
    write(32, b.CreateTrimeshColAvgShape(patch(1 + 2 + 4 + 8 + 16 + 32), tr(), base));
    auto scaled = chrono_types::make_shared<ChVisualMaterial>();
    scaled->SetTextureScale(2, 3);
    scaled->SetOpacity(0.5f);
    write(40, b.CreateTrimeshPbrMatShape(patch(4), tr(), {scaled}));
    write(41, b.CreateTrimeshPbrMatShape(patch(1 + 2 + 4 + 8), tr(), {scaled}));
    write(42, b.CreateTrimeshPbrMatShape(patch(1 + 2 + 4 + 8 + 64), tr(), {scaled, material, material}));
    write(50, b.createFrameSymbol(tr(), 1, false, 1));
    write(51, b.createFrameSymbol(tr(), 2.5f, true, 0.5f));
    write(52, b.createFrameSymbol(tr(), 1, false, 0.75f, ChColor(0.2f, 0.4f, 0.8f), ChColor(1, 1, 1), ChColor(0.9f, 0.3f, 0.3f)));
    auto painted = chrono_types::make_shared<ChVisualMaterial>();
    painted->SetDiffuseColor(base);
    auto segment = chrono_types::make_shared<ChLineSegment>(ChVector3d(1, 2, 3), ChVector3d(-1, 0.5, 4));
    auto arc = chrono_types::make_shared<ChLineArc>(ChCoordsysd(ChVector3d(0.5, 0, 0)), 2, 0.25, 1.75);
    auto path = chrono_types::make_shared<ChLinePath>();
    path->AddSubLine(segment, 1);
    path->AddSubLine(arc, 2.5);
    write(60, b.CreateLineShape(arc, painted, tr(), 7));
    write(61, b.CreateLineShape(path, painted, tr(), 8));
    write(62, b.CreatePathShape(path, painted, tr(), 11));
    write(70, b.CreateUnitSegment(painted, tr(), 1.5f, true));
    write(71, b.CreateSpringShape(painted, tr(), 9, 2.25, 1));
    write(72, b.CreateGrid(0.5, 0.25, 5, 4, ChCoordsysd(), base));
}
CPP
# std::sort leaves the order of equal texture rectangles open. A stable sort fixes it.
sed 's/std::sort(order/std::stable_sort(order/' "$root/src/chrono_vsg/utils/ChShapeBuilderVSG.cpp" > "$tmp/ChShapeBuilderVSG.cpp"
"$compiler" -std=c++17 -O1 -w -I"$tmp" -I"$root/src" -I"$build" -I"$eigen" -isystem "$root/src/chrono_thirdparty" "$tmp/main.cpp" \
    "$tmp/ChShapeBuilderVSG.cpp" "$root/src/chrono_vsg/utils/ChDataUtilsVSG.cpp" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib" \
    -o "$tmp/builder"
"$tmp/builder" "$out/vsg-builder.csv"
