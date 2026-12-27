#!/usr/bin/env bash
# Usage: bash sph-view.sh BUILD OUT (shared Chrono_core with YAML)
# Runs the real ChSphVisualizationVSG.cpp without VulkanSceneGraph and without CUDA. Stand-in headers replace vsg, the
# visual system, which records the calls that it receives, and the fluid system, whose markers this program makes. Its
# panel and the device code of its GPU coloring are left out; the main functions of fsiParticleColor.comp, the shader of
# that coloring, are compiled as C++ on small vector types.
# Headerless OUT/sph-view.csv, one record per row, the scene first:
#   scene, 0, spacing, color of the callback (0 none, 1 height, 2 velocity, 3 density, 4 pressure), range, up or component,
#     bimodal, colormap, planes for SPH and for the walls (0 none, 1 any, 2 all), frame flag, frame, time, free flow duration,
#     domain, numbers of the four kinds of markers, visibility of each kind, boxes visible
#   scene, 1, marker (kind, position, velocity, properties); 2 body (position, active box, tag); 3 plane (point, normal)
#   scene, 10 cloud (kind, count, radius, color, visible); 11 color bar (range, colormap, bimodal, title as characters)
#   scene, 12 marker (kind, number, position, visible, color of the callback or -1); 13 color mode of the shader
#   scene, 14 box (stage, tag, center, half size, quaternion, color, drawn), after OnBindAssets, OnRender,
#     SetActiveBoxVisibility(false, 8), SetActiveBoxVisibility(true, -1)
#   20, range, bimodal, colormap, color mode, scalar, linear color of the shader
#   21, text, settings of ChSphVisualizationVSG::Settings(YAML); 22, text, characters of PrintInfo; 23, text, characters
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/sph-view.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp"/chrono_vsg/utils "$tmp"/chrono_fsi/sph/physics "$tmp"/chrono_fsi/sph/utils "$tmp"/chrono_fsi/sph/visualization
view=$root/src/chrono_fsi/sph/visualization
cp "$view/ChSphVisualizationVSG.h" "$tmp/chrono_fsi/sph/visualization/"
touch "$tmp"/chrono_vsg/utils/{ChDataUtilsVSG,ChShapeBuilderVSG}.h "$tmp"/chrono_fsi/sph/{physics/SphDataManager,utils/SphUtilsTypeConvert}.cuh
gpu='EnsureGpuColoringReady|InitializeGpuColoringResources|UpdateGpuColoring|ConfigureGpuCommands|UpdateGpuColormapBuffer|GetSphParticleCloud'
tr -d '\r' < "$view/ChSphVisualizationVSG.cpp" | sed -E -e '/^class FSISPHStatsVSG/,/^};/d' -e '/FSISPHStatsVSG>\(this\)/d' \
    -e '/AddGuiComponent/d' -e "/^[A-Za-z].* ChSphVisualizationVSG::($gpu)\(/,/^}/d" > "$tmp/view.inc"
shader=$root/data/vsg/shaders/fsiParticleColor.comp
{
    echo 'namespace shader {'
    tr -d '\r' < "$shader" | sed -n '/^const int COLOR_MODE_HEIGHT/,$p' | sed -e 's/\.xyz/.xyz()/g' -e 's/\.length()/.size()/g' \
        -e 's/^void main()/void run()/' -e 's/^    colors\[idx\] = vec4(\(.*\), 1.0);.*/    colors[idx] = vec4(\1, 1.0f);/'
    echo '}'
} > "$tmp/shader.inc"
cat > "$tmp/chrono_vsg/ChVisualSystemVSG.h" <<'CPP'
#pragma once
#include <functional>
#include <memory>
#include <string>
#include <vector>
#include "chrono/assets/ChVisualMaterial.h"
#include "chrono/assets/ChVisualShape.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/physics/ChParticleCloud.h"
namespace vsg {
template <class T> using ref_ptr = std::shared_ptr<T>;
using Mask = unsigned long long;
struct vec4Array {}; struct DescriptorBuffer {}; struct DescriptorSetLayout {}; struct PipelineLayout {}; struct ComputePipeline {};
struct DescriptorSet {}; struct BindDescriptorSets {}; struct BindComputePipeline {}; struct Dispatch {}; struct PipelineBarrier {};
struct Commands {};
struct Placement { chrono::ChFramed frame; chrono::ChVector3d scale; };
inline Placement dmat4CH(const chrono::ChFramed& f, const chrono::ChVector3d& s) { return {f, s}; }
struct MatrixTransform {
    static ref_ptr<MatrixTransform> create() { return std::make_shared<MatrixTransform>(); }
    Placement matrix;
};
struct Node {
    std::shared_ptr<chrono::ChBody> object; int tag = 0; bool visible = false; ref_ptr<MatrixTransform> transform; chrono::ChColor color;
    void setValue(const char*, std::nullptr_t) { object = nullptr; }
    void setValue(const char*, const std::shared_ptr<chrono::ChBody>& v) { object = v; }
    void setValue(const char*, int v) { tag = v; }
    void setValue(const char*, bool v) { visible = v; }
    void setValue(const char*, const ref_ptr<MatrixTransform>& v) { transform = v; }
    bool getValue(const char*, std::shared_ptr<chrono::ChBody>& v) { v = object; return true; }
    bool getValue(const char*, int& v) { v = tag; return true; }
    bool getValue(const char*, bool& v) { v = visible; return true; }
    bool getValue(const char*, ref_ptr<MatrixTransform>& v) { v = transform; return true; }
};
struct Switch {
    struct Child { Mask mask; ref_ptr<Node> node; };
    static ref_ptr<Switch> create() { return std::make_shared<Switch>(); }
    void addChild(Mask mask, const ref_ptr<Node>& node) { children.push_back({mask, node}); }
    std::vector<Child> children;
};
}  // namespace vsg
namespace chrono {
namespace vsg3d {
struct ShapeBuilder {
    vsg::ref_ptr<vsg::Node> CreatePbrShape(ChVisualShape::Type type, std::shared_ptr<ChVisualMaterial> m, vsg::ref_ptr<vsg::MatrixTransform>, bool wire, int) {
        if (type != ChVisualShape::Type::BOX || !wire) throw std::runtime_error("unexpected shape");
        auto node = std::make_shared<vsg::Node>();
        node->color = m->GetDiffuseColor();
        return node;
    }
};
struct SceneRoot { void addChild(const vsg::ref_ptr<vsg::Switch>& s) { boxes = s; } vsg::ref_ptr<vsg::Switch> boxes; };
struct ColorBar { std::string title; ChVector2d range; ChColormap::Type type; bool bimodal; };
struct ChVisualSystemVSG {
    struct ParticleCloud { std::shared_ptr<ChParticleCloud> pcloud; };
    std::vector<ChSystem*> systems;
    std::vector<ParticleCloud> clouds;
    std::vector<ColorBar> bars;
    std::map<int, bool> cloud_visible;
    std::shared_ptr<SceneRoot> scene = std::make_shared<SceneRoot>();
    bool ready = false, images = true;
    std::string folder;
    CameraVerticalDir vertical = CameraVerticalDir::Y;
    std::vector<ChSystem*>& GetSystems() { return systems; }
    std::vector<ParticleCloud>& GetParticleClouds() { return clouds; }
    void AttachSystem(ChSystem* s) { systems.push_back(s); }
    void SetCameraVertical(CameraVerticalDir d) { vertical = d; }
    void SetParticleCloudVisibility(bool v, int tag) { cloud_visible[tag] = v; }
    size_t AddGuiColorbar(const std::string& t, const ChVector2d& r, ChColormap::Type c, bool b, float) { bars.push_back({t, r, c, b}); return 0; }
    void SetImageOutput(bool v) { images = v; }
    void SetImageOutputDirectory(const std::string& d) { folder = d; }
    bool ShadowsEnabled() const { return false; }
    bool IsInitialized() const { return ready; }
    void BindItem(std::shared_ptr<ChPhysicsItem>) {}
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
cat > "$tmp/chrono_fsi/sph/ChFsiSystemSPH.h" <<'CPP'
#pragma once
#include <cmath>
#include <map>
#include "chrono/geometry/ChGeometry.h"
#include "chrono/physics/ChBody.h"
namespace chrono {
namespace fsi {
namespace sph {
using Real = float;
struct Real3 { Real x, y, z; };
inline Real3 ToReal3(const ChVector3d& v) { return {(Real)v.x(), (Real)v.y(), (Real)v.z()}; }
inline ChVector3d ToChVector(const Real3& v) { return {v.x, v.y, v.z}; }
inline Real dot(const Real3& a, const Real3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Real length(const Real3& a) { return std::sqrt(dot(a, a)); }
struct Params { double free_flow_duration; };
struct ChFsiFluidSystemSPH {
    struct SplashsurfParameters { double smoothing_length = 1.5, cube_size = 0.5, surface_threshold = 0.6; };
    std::vector<Real3> pos, vel, prop;
    int count[4] = {0, 0, 0, 0};
    double spacing = 0, time = 0;
    Params params = {0};
    ChAABB domain;
    bool m_use_ad = true;
    std::vector<ChAABB> m_ad_body;
    int GetNumFluidMarkers() const { return count[0]; }
    int GetNumBoundaryMarkers() const { return count[1]; }
    int GetNumRigidBodyMarkers() const { return count[2]; }
    int GetNumFleaMeshMarkers() const { return count[3]; }
    double GetInitialSpacing() const { return spacing; }
    double GetSimTime() const { return time; }
    double GetRtf() const { return 0; }
    const Params& GetParams() const { return params; }
    const ChAABB& GetComputationalDomain() const { return domain; }
    std::vector<Real3> GetPositions() const { return pos; }
    std::vector<Real3> GetVelocities() const { return vel; }
    std::vector<Real3> GetProperties() const { return prop; }
};
struct FsiBody { std::shared_ptr<ChBody> body; size_t index; };
struct ChFsiSystemSPH {
    ChFsiFluidSystemSPH fluid;
    std::vector<std::shared_ptr<FsiBody>> bodies;
    ChFsiFluidSystemSPH& GetFluidSystemSPH() { return fluid; }
    const std::vector<std::shared_ptr<FsiBody>>& GetBodies() const { return bodies; }
    double GetSimTime() const { return fluid.time; }
    double GetRtf() const { return 0; }
};
}  // namespace sph
}  // namespace fsi
}  // namespace chrono
CPP
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/utils/ChConstants.h"
#include "chrono_thirdparty/yaml-cpp/include/yaml-cpp/yaml.h"
#define private public
#include "chrono_fsi/sph/visualization/ChSphVisualizationVSG.h"
#undef private
#include "view.inc"
namespace chrono {
namespace fsi {
namespace sph {
void ChSphVisualizationVSG::EnsureGpuColoringReady(size_t) {}
void ChSphVisualizationVSG::UpdateGpuColoring(size_t) {}
}  // namespace sph
}  // namespace fsi
}  // namespace chrono

namespace shader {
using uint = unsigned int;
struct vec3 {
    float x, y, z;
    explicit vec3(float a) : x(a), y(a), z(a) {}
    vec3(float a, float b, float c) : x(a), y(b), z(c) {}
};
vec3 operator/(vec3 a, double s) { return {a.x / (float)s, a.y / (float)s, a.z / (float)s}; }
vec3 operator+(vec3 a, double s) { return {a.x + (float)s, a.y + (float)s, a.z + (float)s}; }
struct vec4 {
    float x = 0, y = 0, z = 0, w = 0;
    vec4() {}
    vec4(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
    vec4(vec3 v, float d) : x(v.x), y(v.y), z(v.z), w(d) {}
    vec3 xyz() const { return {x, y, z}; }
};
float clamp(float v, double lo, double hi) { return std::min(std::max(v, (float)lo), (float)hi); }
float dot(vec3 a, vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
float length(vec3 a) { return std::sqrt(dot(a, a)); }
float mix1(float a, float b, float t) { return a * (1 - t) + b * t; }
vec3 mix(vec3 a, vec3 b, float t) { return {mix1(a.x, b.x, t), mix1(a.y, b.y, t), mix1(a.z, b.z, t)}; }
vec3 mix(vec3 a, vec3 b, vec3 t) { return {mix1(a.x, b.x, t.x), mix1(a.y, b.y, t.y), mix1(a.z, b.z, t.z)}; }
vec3 pow(vec3 a, vec3 b) { return {std::pow(a.x, b.x), std::pow(a.y, b.y), std::pow(a.z, b.z)}; }
vec3 step(vec3 e, vec3 v) { return {v.x < e.x ? 0.f : 1.f, v.y < e.y ? 0.f : 1.f, v.z < e.z ? 0.f : 1.f}; }
using std::abs;
using std::floor;
int min(int a, int b) { return std::min(a, b); }
struct { uint x = 0; } gl_GlobalInvocationID;
std::vector<vec4> positions(1), velocities(1), properties(1), colors(1), colormap;
struct { vec4 rangeInfo, upInfo, extraInfo; } params;
}  // namespace shader
#include "shader.inc"

using namespace chrono;
using namespace chrono::fsi::sph;
using V = ChSphVisualizationVSG;

static std::ofstream csv;
static int scene = -1;
struct Row {
    Row(int code, bool in_scene = true) { if (in_scene) csv << scene << ','; csv << code; }
    ~Row() { csv << '\n'; }
    Row& operator()(double v) { csv << ',' << v; return *this; }
    Row& operator()(const ChVector3d& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const Real3& v) { return (*this)(v.x)(v.y)(v.z); }
    Row& operator()(const ChQuaterniond& q) { return (*this)(q.e0())(q.e1())(q.e2())(q.e3()); }
    Row& operator()(const ChColor& c) { return (*this)(c.R)(c.G)(c.B); }
    Row& operator()(const std::string& s) { for (unsigned char c : s) (*this)((double)c); return *this; }
};

struct Setup {
    int color; ChVector2d range; ChVector3d up; int component; bool bimodal; ChColormap::Type map;
    int planes[2]; bool moved; ChFramed frame; double time, flow; bool visible[4]; bool boxes;
};

static void run(const Setup& s, std::mt19937& gen) {
    scene++;
    std::uniform_real_distribution<float> unit(-1.f, 1.f);
    auto random = [&](double a, double b, double c) { return Real3{(float)a * unit(gen), (float)b * unit(gen), (float)c * unit(gen)}; };
    ChFsiSystemSPH fsi;
    auto& f = fsi.fluid;
    f.spacing = 0.04 + 0.01 * scene;
    f.time = s.time;
    f.params.free_flow_duration = s.flow;
    f.domain = ChAABB(ChVector3d(-2, -1.5, -1), ChVector3d(3, 1.25, 2 + scene));
    const int counts[4] = {24, 9, 5, 3};
    {
    Row head(0);
    head(f.spacing)(s.color)(s.range.x())(s.range.y())(s.up)(s.component)(s.bimodal)((int)s.map)(s.planes[0])(s.planes[1]);
    head(s.moved)(s.frame.GetPos())(s.frame.GetRot())(s.time)(s.flow)(f.domain.min)(f.domain.max);
    for (int c : counts) head(c);
    for (bool v : s.visible) head(v);
    head(s.boxes);
    }
    for (int kind = 0; kind < 4; kind++) {
        f.count[kind] = counts[kind];
        for (int i = 0; i < counts[kind]; i++) {
            f.pos.push_back(random(1, 1, 1));
            f.vel.push_back(random(2, 1, 0.5));
            auto p = random(0, 1500, 0);
            f.prop.push_back({1000 + 20 * unit(gen), p.y, 0.001f});
            Row(1)(kind)(f.pos.back())(f.vel.back())(f.prop.back());
        }
    }
    const int tags[2] = {3, 8};
    for (int i = 0; i < 2; i++) {
        auto body = chrono_types::make_shared<ChBody>();
        body->SetPos(ChVector3d(0.3 + i, -0.2, 0.7 * i));
        body->SetRot(QuatFromAngleZ(0.4 * i));
        body->SetTag(tags[i]);
        f.m_ad_body.push_back(ChAABB(ChVector3d(-0.5, -0.4 - i, -0.3), ChVector3d(0.7, 0.4, 0.5)));
        auto b = std::make_shared<FsiBody>();
        b->body = body;
        b->index = i;
        fsi.bodies.push_back(b);
        Row(2)(body->GetPos())(body->GetRot())(f.m_ad_body[i].min)(f.m_ad_body[i].max)(tags[i]);
    }
    std::vector<MarkerPlanesVisibilityCallback::Plane> planes = {{{0.1, 0, 0}, {1, 0.2, 0}}, {{0, 0, 0.2}, {0, -0.5, 2}}};
    for (const auto& p : planes) Row(3)(p.point)(p.normal);

    vsg3d::ChVisualSystemVSG vis;
    V view(&fsi);
    view.m_vsys = &vis;
    std::shared_ptr<V::ParticleColorCallback> color;
    if (s.color == 1) color = chrono_types::make_shared<ParticleHeightColorCallback>(s.range.x(), s.range.y(), s.up);
    if (s.color == 2) color = chrono_types::make_shared<ParticleVelocityColorCallback>(s.range.x(), s.range.y(), (ParticleVelocityColorCallback::Component)s.component);
    if (s.color == 3) color = chrono_types::make_shared<ParticleDensityColorCallback>(s.range.x(), s.range.y());
    if (s.color == 4) color = chrono_types::make_shared<ParticlePressureColorCallback>(s.range.x(), s.range.y(), s.bimodal);
    if (color) view.SetSPHColorCallback(color, s.map);
    auto mode = [&](int m) { return chrono_types::make_shared<MarkerPlanesVisibilityCallback>(planes, (MarkerPlanesVisibilityCallback::Mode)(m - 1)); };
    if (s.planes[0]) view.SetSPHVisibilityCallback(mode(s.planes[0]));
    if (s.planes[1]) view.SetBCEVisibilityCallback(mode(s.planes[1]));
    if (s.moved) view.SetMarkersFrame(s.frame);
    view.EnableFluidMarkers(s.visible[0]);
    view.EnableBoundaryMarkers(s.visible[1]);
    view.EnableRigidBodyMarkers(s.visible[2]);
    view.EnableFeaMeshMarkers(s.visible[3]);
    if (scene == 1) {
        view.SetColorFluidMarkers(ChColor(1, 0, 0));
        view.SetColorBoundaryMarkers(ChColor(0.1f, 0.2f, 0.3f));
        view.SetColorRigidBodyMarkers(ChColor(0.4f, 0.5f, 0.6f));
        view.SetColorFeaMeshMarkers(ChColor(0.7f, 0.8f, 0.9f));
    }
    view.m_active_boxes = s.boxes;
    view.SetImageOutputDirectory("frames");
    view.OnAttach();
    view.OnInitialize();
    if (vis.vertical != CameraVerticalDir::Z || vis.systems.size() != 1 || vis.images || vis.folder != "frames") throw std::runtime_error("setup");
    std::vector<std::shared_ptr<ChParticleCloud>> clouds = {view.m_sph_cloud, view.m_bndry_bce_cloud, view.m_rigid_bce_cloud, view.m_flex_bce_cloud};
    for (int kind = 0; kind < 4; kind++) {
        auto shape = std::dynamic_pointer_cast<ChVisualShapeSphere>(clouds[kind]->GetVisualShape(0));
        Row(10)(kind)((double)clouds[kind]->GetNumParticles())(shape->GetRadius())(shape->GetColor())(vis.cloud_visible[kind]);
    }
    for (const auto& b : vis.bars) Row(11)(b.range.x())(b.range.y())((int)b.type)(b.bimodal)(b.title);
    auto boxes = [&](int stage) {
        for (const auto& c : vis.scene->boxes->children) {
            const auto& m = c.node->transform->matrix;
            Row(14)(stage)(c.node->tag)(m.frame.GetPos())(m.scale)(m.frame.GetRot())(c.node->color)((double)c.mask);
        }
    };
    view.OnBindAssets();
    boxes(0);
    vis.ready = true;
    view.OnRender();
    for (int kind = 0; kind < 4; kind++) {
        if (!s.visible[kind]) continue;
        for (int i = 0; i < counts[kind]; i++) {
            bool shown = clouds[kind]->IsVisible(i);
            Row r(12);
            r(kind)(i)(clouds[kind]->Particle(i).GetPos())(shown);
            if (kind == 0 && color) r(clouds[kind]->GetVisualColor(i)); else r(-1);
        }
    }
    Row(13)((int)view.DetermineColorMode())(view.ShouldUseGpuColoring(counts[0]))(view.ShouldUseGpuColoring(0));
    boxes(1);
    view.SetActiveBoxVisibility(false, 8);
    boxes(2);
    view.SetActiveBoxVisibility(true, -1);
    boxes(3);
}

static void shade(double lo, double hi, bool bimodal, ChColormap::Type map, int mode) {
    ChColormap c(map);
    shader::colormap.clear();
    for (int i = 0; i < 512; i++) {
        const ChColor color = c.Get(i / 511.);
        shader::colormap.push_back(shader::vec4(color.R, color.G, color.B, 1));
    }
    const float a = (float)lo, b = (float)hi, d = b - a;
    shader::params.rangeInfo = shader::vec4(a, b, std::abs(d) > 1e-6f ? 1.0f / d : 0.0f, (float)mode);
    shader::params.upInfo = shader::vec4(0, 0, 1, 1);
    shader::params.extraInfo = shader::vec4(512, bimodal, 0, 0);
    for (int i = -2; i <= 22; i++) {
        const float v = (float)(lo + (hi - lo) * i / 20.);
        shader::positions[0] = shader::vec4(0, 0, mode == 1 ? v : 0, 1);
        shader::velocities[0] = shader::vec4(mode == 3 || mode == 2 ? v : 0, mode == 4 ? v : 0, mode == 5 ? v : 0, 0);
        shader::properties[0] = shader::vec4(mode == 6 ? v : 0, mode == 7 ? v : 0, 0, 0);
        shader::run();
        const auto& o = shader::colors[0];
        Row(20, false)(lo)(hi)(bimodal)((int)map)(mode)(v)(o.x)(o.y)(o.z);
    }
}

static void settings(int id, const char* text) {
    Row(23, false)(id)(std::string(text));
    V::Settings read = *text ? V::Settings::Read(YAML::Load(text)) : V::Settings();
    V::Settings s;
    s = V::Settings(read);
    {
    Row r(21, false);
    r(id)(s.sph_markers)(s.bndry_bce_markers)(s.rigid_bce_markers)(s.flex_bce_markers)(s.active_boxes)((int)s.colormap)(s.use_splashsurf);
    r(s.splashsurf_params.smoothing_length)(s.splashsurf_params.cube_size)(s.splashsurf_params.surface_threshold);
    auto c = s.color_callback;
    r(c ? c->GetDataRange().x() : 0)(c ? c->GetDataRange().y() : 0)(c && c->IsBimodal())((bool)s.visibility_callback_sph)((bool)s.visibility_callback_bce);
    auto p = std::dynamic_pointer_cast<MarkerPlanesVisibilityCallback>(s.visibility_callback_sph ? s.visibility_callback_sph : s.visibility_callback_bce);
    r(p ? (double)p->m_planes.size() : 0)(p ? (int)p->m_mode : -1)(c ? c->GetTile() : std::string());
    }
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
    std::mt19937 gen(5);
    const ChFramed at(ChVector3d(0.5, -1, 0.25), QuatFromAngleAxis(0.7, ChVector3d(1, 2, -1).GetNormalized()));
    using C = ChColormap::Type;
    run({1, {-0.8, 0.9}, {0.3, -0.2, 1}, 0, false, C::JET, {1, 2}, false, {}, 0.1, 0.5, {true, true, true, true}, true}, gen);
    run({2, {0, 1.5}, {0, 0, 1}, 3, false, C::FAST, {2, 1}, true, at, 0.5, 0.5, {true, true, true, true}, true}, gen);
    run({2, {0, 1.5}, {0, 0, 1}, 0, false, C::PLASMA, {0, 0}, false, {}, 0.7, 0.5, {true, false, true, true}, false}, gen);
    run({2, {0, 0.8}, {0, 0, 1}, 1, false, C::COPPER, {0, 1}, true, at, 0.7, 0, {true, true, false, true}, false}, gen);
    run({2, {0, 0.4}, {0, 0, 1}, 2, false, C::INFERNO, {1, 0}, false, {}, 0, 0, {true, true, true, false}, true}, gen);
    run({3, {985, 1012}, {0, 0, 1}, 0, false, C::KINDLMANN, {0, 0}, false, {}, 0, 0, {true, true, true, true}, true}, gen);
    run({4, {-900, 1200}, {0, 0, 1}, 0, true, C::JET, {0, 0}, false, {}, 0, 0, {true, true, true, true}, true}, gen);
    run({4, {-900, 1200}, {0, 0, 1}, 0, false, C::BLACK_BODY, {0, 0}, false, {}, 0, 0, {true, true, true, true}, true}, gen);
    run({0, {0, 1}, {0, 0, 1}, 0, false, C::JET, {2, 2}, true, at, 0, 0, {false, false, true, true}, true}, gen);
    shade(-0.8, 0.9, false, C::JET, 1);
    shade(0, 1.5, false, C::FAST, 2);
    shade(0, 1.5, false, C::PLASMA, 3);
    shade(0, 0.8, false, C::COPPER, 4);
    shade(0, 0.4, false, C::INFERNO, 5);
    shade(985, 1012, false, C::KINDLMANN, 6);
    shade(-900, 1200, true, C::JET, 7);
    shade(-900, 1200, false, C::BLACK_BODY, 7);
    settings(0, "");
    settings(1, "sph_markers: false\nbndry_bce_markers: true\nrigid_bce_markers: false\nflex_bce_markers: false\nactive_boxes: true\n");
    settings(2,
             "color_map:\n  type: height\n  map: plasma\n  min: -1.5\n  max: 2\n  up: [0, 1, 0]\n"
             "splashsurf:\n  smoothing_length: 2.5\n  cube_size: 0.75\n  surface_threshold: 0.55\n");
    settings(3,
             "color_map:\n  type: VELOCITY\n  map: JET\n  min: 0\n  max: 3\n"
             "visibility:\n  planes:\n    - point: [0, 0, 0]\n      normal: [0, 1, 0]\n  mode: ANY\n");
    settings(4,
             "color_map:\n  type: DENSITY\n  map: COPPER\n  min: 990\n  max: 1010\nvisibility:\n  SPH: false\n  planes:\n"
             "    - point: [0, 0, 0]\n      normal: [0, 1, 0]\n    - point: [1, 0, 0]\n      normal: [1, 0, 0]\n");
    settings(5,
             "color_map:\n  type: PRESSURE\n  map: FAST\n  min: -100\n  max: 200\n  bimodal: true\n"
             "visibility:\n  BCE: false\n  mode: ALL\n  planes:\n    - point: [0, 0, 1]\n      normal: [0, 1, 0]\n");
    csv.close();
    return csv ? 0 : 1;
}
CPP
sed -i 's|chrono_thirdparty/yaml-cpp/include/yaml-cpp/yaml.h|yaml-cpp/yaml.h|; s|#include "chrono/utils/ChConstants.h"||' "$tmp/reference.cpp"
"$compiler" -std=c++17 -O0 -g0 -w -DEIGEN_DONT_PARALLELIZE -DCHRONO_HAS_YAML -DCH_API_COMPILE_FSI -I"$tmp" -I"$root/src" -I"$build" -I"$yaml" \
    -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lyaml-cpp -o "$tmp/reference"
"$tmp/reference" "$out/sph-view.csv" "$root/data/"
