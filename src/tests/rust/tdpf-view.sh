#!/usr/bin/env bash
# Usage: bash tdpf-view.sh BUILD OUT (shared Chrono_core with YAML)
# Runs the real ChTdpfVisualizationVSG.cpp without VulkanSceneGraph and without SEA-Stack. Stand-in headers replace vsg,
# the visual system, which records the calls that it receives, and the fluid system, whose waves are two deep-water Airy
# components written here, so the waves of SEA-Stack are not part of the reference. Its panel is left out.
# Headerless OUT/tdpf-view.csv, one record per row, the scene first:
#   scene, 0, center, size, resolution, wireframe, mode, range, colormap, opacity, visible, frequency
#   scene, 1, step, time, buffers changed, shape drawn; step -1 is the state after OnBindAssets
#   scene, 2, step, corner, position, normal, color with alpha: every corner of every eleventh triangle
#   scene, 3, corner, texture coordinates of the same corners; 4 color bar (range, colormap, bimodal, title)
#   10, omega, wave number, direction, amplitude, phase of a component
#   20, mode, characters of its name; 21, text, settings; 22, text, characters of PrintInfo; 23, text, characters
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tdpf-view.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp"/chrono_vsg/{utils,impl} "$tmp"/chrono_fsi/tdpf/visualization
view=$root/src/chrono_fsi/tdpf/visualization
cp "$view/ChTdpfVisualizationVSG.h" "$tmp/chrono_fsi/tdpf/visualization/"
touch "$tmp"/chrono_vsg/utils/{ChDataUtilsVSG,ChShapeBuilderVSG}.h "$tmp"/chrono_vsg/impl/VSGvisitors.h
tr -d '\r' < "$view/ChTdpfVisualizationVSG.cpp" | sed -e '/^class FSITDPFStatsVSG/,/^};/d' -e '/FSITDPFStatsVSG>(this)/d' \
    -e '/AddGuiComponent/d' > "$tmp/view.inc"
cat > "$tmp/chrono_vsg/ChVisualSystemVSG.h" <<'CPP'
#pragma once
#include <memory>
#include <string>
#include <vector>
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
namespace vsg {
template <class T> using ref_ptr = std::shared_ptr<T>;
using Mask = unsigned long long;
enum Variance { STATIC_DATA, DYNAMIC_DATA };
template <int N> struct Array {
    std::vector<float> v;
    int changes = 0;
    struct { Variance dataVariance = STATIC_DATA; } properties;
    size_t size() const { return v.size() / N; }
    float* data() { return v.data(); }
    void dirty() { changes++; }
};
using vec3Array = Array<3>;
using vec4Array = Array<4>;
struct MatrixTransform {
    static ref_ptr<MatrixTransform> create() { return std::make_shared<MatrixTransform>(); }
    chrono::ChFramed matrix;
};
inline chrono::ChFramed dmat4CH(const chrono::ChFramed& f) { return f; }
struct Group { ref_ptr<vec3Array> vertices, normals; ref_ptr<vec4Array> colors; float opacity; bool wireframe; };
struct Switch {
    struct Child { Mask mask; ref_ptr<Group> node; };
    static ref_ptr<Switch> create() { return std::make_shared<Switch>(); }
    void addChild(Mask mask, const ref_ptr<Group>& node) { children.push_back({mask, node}); }
    std::vector<Child> children;
};
template <class T> T visit(const ref_ptr<Group>& g) { return T{g}; }
}  // namespace vsg
template <int N> struct FindVec3BufferData {
    vsg::ref_ptr<vsg::Group> g;
    vsg::ref_ptr<vsg::vec3Array> getBufferData() { return N == 0 ? g->vertices : g->normals; }
};
template <int N> struct FindVec4BufferData {
    vsg::ref_ptr<vsg::Group> g;
    vsg::ref_ptr<vsg::vec4Array> getBufferData() { return g->colors; }
};
namespace chrono {
namespace vsg3d {
struct ShapeBuilder {
    // The corners of CreateTrimeshColShape: the opacity goes to its material, and the vertex colors have the alpha 1 of
    // vec4CH (ChShapeBuilderVSG.cpp:309 and :385).
    vsg::ref_ptr<vsg::Group> CreateTrimeshColShape(std::shared_ptr<ChTriangleMeshConnected> mesh, vsg::ref_ptr<vsg::MatrixTransform>, const ChColor&,
                                                   float opacity, bool, bool wireframe) {
        auto g = std::make_shared<vsg::Group>();
        g->vertices = std::make_shared<vsg::vec3Array>();
        g->normals = std::make_shared<vsg::vec3Array>();
        g->colors = std::make_shared<vsg::vec4Array>();
        g->opacity = opacity;
        g->wireframe = wireframe;
        for (const auto& f : mesh->GetIndicesVertices())
            for (int i = 0; i < 3; i++) {
                const auto& p = mesh->GetCoordsVertices()[f[i]];
                const auto& c = mesh->GetCoordsColors()[f[i]];
                for (double x : {p.x(), p.y(), p.z()}) g->vertices->v.push_back((float)x);
                for (float x : {0.f, 0.f, 0.f}) g->normals->v.push_back(x);
                for (float x : {c.R, c.G, c.B, 1.f}) g->colors->v.push_back(x);
            }
        return g;
    }
};
struct SceneRoot { void addChild(const vsg::ref_ptr<vsg::Switch>& s) { waves = s; } vsg::ref_ptr<vsg::Switch> waves; };
struct Component { bool visible = true; void SetVisibility(bool v) { visible = v; } };
struct ColorBar { std::string title; ChVector2d range; ChColormap::Type type; bool bimodal; };
struct ChVisualSystemVSG {
    std::vector<ChSystem*> systems;
    std::vector<ColorBar> bars;
    std::vector<std::shared_ptr<Component>> components;
    std::shared_ptr<SceneRoot> scene = std::make_shared<SceneRoot>();
    bool ready = false, images = true;
    std::string folder;
    CameraVerticalDir vertical = CameraVerticalDir::Y;
    std::vector<ChSystem*>& GetSystems() { return systems; }
    void AttachSystem(ChSystem* s) { systems.push_back(s); }
    void SetCameraVertical(CameraVerticalDir d) { vertical = d; }
    size_t AddGuiColorbar(const std::string& t, const ChVector2d& r, ChColormap::Type c, bool b, float) {
        bars.push_back({t, r, c, b});
        components.push_back(std::make_shared<Component>());
        return components.size() - 1;
    }
    std::shared_ptr<Component> GetGuiComponent(size_t id) { return components.at(id); }
    void SetImageOutput(bool v) { images = v; }
    void SetImageOutputDirectory(const std::string& d) { folder = d; }
    bool IsInitialized() const { return ready; }
    std::shared_ptr<SceneRoot> GetVSGScene() { return scene; }
    std::shared_ptr<ShapeBuilder> GetVSGShapeBuilder() { return std::make_shared<ShapeBuilder>(); }
};
struct ChVisualSystemVSGPlugin {
    virtual ~ChVisualSystemVSGPlugin() {}
    virtual void OnAttach() {}
    virtual void OnInitialize() {}
    virtual void OnBindAssets() {}
    virtual void OnRender() {}
    ChVisualSystemVSG* m_vsys = nullptr;
};
}  // namespace vsg3d
}  // namespace chrono
CPP
cat > "$tmp/chrono_fsi/tdpf/ChFsiSystemTDPF.h" <<'CPP'
#pragma once
#include <cmath>
#include <vector>
#include "chrono/core/ChVector3.h"
namespace chrono {
namespace fsi {
namespace tdpf {
struct Airy { double omega, k, direction, amplitude, phase; };
struct ChFsiFluidSystemTDPF {
    std::vector<Airy> waves;
    double time = 0;
    double GetSimTime() const { return time; }
    double GetRtf() const { return 0; }
    double Angle(const Airy& w, const ChVector3d& p) const {
        return w.k * std::cos(w.direction) * p.x() + w.k * std::sin(w.direction) * p.y() - w.omega * time + w.phase;
    }
    double GetWaveElevation(const ChVector3d& p) const {
        double sum = 0;
        for (const auto& w : waves) sum += w.amplitude * std::cos(Angle(w, p));
        return sum;
    }
    ChVector3d GetWaveVelocity(const ChVector3d& p, double) const {
        ChVector3d v(0);
        for (const auto& w : waves) {
            const double speed = w.omega * w.amplitude * std::exp(w.k * p.z()), a = Angle(w, p);
            v += ChVector3d(speed * std::cos(a) * std::cos(w.direction), speed * std::cos(a) * std::sin(w.direction), speed * std::sin(a));
        }
        return v;
    }
};
struct ChFsiSystemTDPF {
    ChFsiFluidSystemTDPF fluid;
    ChFsiFluidSystemTDPF& GetFluidSystemTDPF() { return fluid; }
    double GetSimTime() const { return fluid.time; }
    double GetRtf() const { return 0; }
};
}  // namespace tdpf
}  // namespace fsi
}  // namespace chrono
CPP
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "yaml-cpp/yaml.h"
#define private public
#include "chrono_fsi/tdpf/visualization/ChTdpfVisualizationVSG.h"
#undef private
#include "view.inc"

using namespace chrono;
using namespace chrono::fsi::tdpf;
using V = ChTdpfVisualizationVSG;

static std::ofstream csv;
static int scene = -1;
struct Row {
    Row(int code, bool in_scene = true) { if (in_scene) csv << scene << ','; csv << code; }
    ~Row() { csv << '\n'; }
    Row& operator()(double v) { csv << ',' << v; return *this; }
    Row& operator()(const ChVector2d& v) { return (*this)(v.x())(v.y()); }
    Row& operator()(const std::string& s) { for (unsigned char c : s) (*this)((double)c); return *this; }
};

struct Setup {
    ChVector2d center, size; double resolution; bool wireframe; V::ColorMode mode; ChVector2d range; ChColormap::Type map; float opacity;
    bool visible; double frequency;
};
static const std::vector<Airy> waves = {{1.1, 1.21 / 9.81, 0.4, 0.8, 0.3}, {2.3, 5.29 / 9.81, -1.2, 0.25, -1.1}};

static void run(const Setup& s) {
    scene++;
    ChFsiSystemTDPF fsi;
    fsi.fluid.waves = waves;
    vsg3d::ChVisualSystemVSG vis;
    V view(&fsi);
    if (view.m_waves_visible || view.m_update_freq != 20 || view.m_wave_mesh.resolution != 100 || view.GetColormapType() != ChColormap::Type::BLUE)
        throw std::runtime_error("defaults");
    view.m_vsys = &vis;
    view.SetWaveMeshParams(s.center, s.size, s.resolution);
    view.SetWaveMeshWireframe(s.wireframe);
    view.SetWaveMeshColorMode(s.mode, s.range);
    view.SetWaveMeshColormap(s.map, s.opacity);
    view.SetWaveMeshVisibility(true);
    view.SetWaveMeshUpdateFrequency(s.frequency);
    Row(0)(s.center)(s.size)(s.resolution)(s.wireframe)((int)s.mode)(s.range)((int)s.map)(s.opacity)(s.visible)(s.frequency);
    view.OnAttach();
    view.OnInitialize();
    const auto& b = vis.bars.at(0);
    Row(4)(b.range)((int)b.type)(b.bimodal)(b.title);
    view.OnBindAssets();
    vis.ready = true;
    const auto shape = vis.scene->waves->children.at(0).node;
    if (shape->wireframe != s.wireframe || shape->opacity != s.opacity) throw std::runtime_error("shape");
    int changes = 0;
    auto print = [&](int step, double time) {
        const auto& child = vis.scene->waves->children[0];
        Row(1)(step)(time)(shape->vertices->changes > changes)((double)child.mask);
        changes = shape->vertices->changes;
        for (size_t f = 0; f < shape->vertices->size() / 3; f += 11)
            for (size_t c = 3 * f; c < 3 * f + 3; c++) {
                Row r(2);
                r(step)((double)c);
                for (int i = 0; i < 3; i++) r(shape->vertices->v[3 * c + i]);
                for (int i = 0; i < 3; i++) r(shape->normals->v[3 * c + i]);
                for (int i = 0; i < 4; i++) r(shape->colors->v[4 * c + i]);
            }
    };
    print(-1, 0);
    auto& mesh = *view.m_wave_mesh.trimesh;
    for (size_t f = 0; f < mesh.GetNumTriangles(); f += 11)
        for (int i = 0; i < 3; i++) {
            const auto& uv = mesh.GetCoordsUV()[mesh.GetIndicesVertices()[f][i]];
            Row(3)((double)(3 * f + i))((float)uv.x())((float)uv.y());
        }
    int step = 0;
    for (double time : {0.01, 0.06, 0.1, 0.13, 1.7}) {
        // The surface is hidden for one step.
        view.SetWaveMeshVisibility(s.visible || step != 2);
        fsi.fluid.time = time;
        view.OnRender();
        print(step++, time);
    }
}

static void settings(int id, const char* text) {
    Row(23, false)(id)(std::string(text));
    V::Settings read = *text ? V::Settings::Read(YAML::Load(text)) : V::Settings();
    V::Settings s;
    s = V::Settings(read);
    Row(21, false)(id)((int)s.colormap)(s.range)(s.update_fps)((int)s.mode);
    std::ostringstream info;
    auto* old = std::cout.rdbuf(info.rdbuf());
    s.PrintInfo();
    std::cout.rdbuf(old);
    Row(22, false)(id)(info.str());
}

int main(int argc, char** argv) {
    SetChronoDataPath(argv[2]);
    csv.open(argv[1]);
    csv << std::setprecision(17);
    using C = ChColormap::Type;
    using M = V::ColorMode;
    for (const auto& w : waves) Row(10, false)(w.omega)(w.k)(w.direction)(w.amplitude)(w.phase);
    run({{0, 0}, {40, 30}, 9, false, M::HEIGHT, {-0.9, 1}, C::JET, 1, true, 20});
    run({{5, -3}, {60, 20}, 8, false, M::VELOCITY_MAG, {0, 1.2}, C::FAST, 0.7f, false, 30});
    run({{0, 2}, {25, 25}, 7, false, M::VELOCITY_X, {-1, 0.8}, C::PLASMA, 0.5f, true, 15});
    run({{0, 0}, {25, 35}, 7, false, M::VELOCITY_Y, {-0.5, 0.6}, C::COPPER, 1, true, 100});
    run({{-9, 0}, {25, 35}, 7, false, M::VELOCITY_Z, {-1, 1}, C::INFERNO, 1, false, 20});
    run({{1, 1}, {10, 10}, 6, false, M::NONE, {0, 0}, C::JET, 0.25f, true, 20});
    run({{1, 1}, {30, 10}, 6, true, M::HEIGHT, {1, -1}, C::JET, 1, true, 20});
    for (int m = 0; m < 6; m++) Row(20, false)(m)(V::GetWaveMeshColorModeAsString((M)m));
    settings(0, "");
    settings(1, "update_fps: 12.5\n");
    settings(2, "color_map:\n  type: height\n  map: plasma\n  min: -1.5\n  max: 2.25\n");
    settings(3, "update_fps: 60\ncolor_map:\n  type: VELOCITY\n  max: 3\n");
    settings(4, "color_map:\n  type: NONE\n  map: JET\n");
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O0 -g0 -w -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCHRONO_HAS_YAML -DCH_API_COMPILE_FSI -I"$tmp" -I"$root/src" -I"$build" \
    -I"$yaml" -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp -o "$tmp/reference"
"$tmp/reference" "$out/tdpf-view.csv" "$root/data/"
