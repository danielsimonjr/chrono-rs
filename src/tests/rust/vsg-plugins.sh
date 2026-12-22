#!/usr/bin/env bash
# Usage: bash src/tests/rust/vsg-plugins.sh BUILD OUT (FEA-enabled shared Chrono_core)
# Runs the code of chrono_vsg/plugins without VulkanSceneGraph: ChForceNetworkVSG::SetSegments,
# ChModalVisualizationVSG::OnRender and ChFfrfVisualizationVSG. Small types stand in for the array
# containers and the visual system. A body with random reduction data replaces the finite element
# model.
# Headerless cpp.csv, one record per row:
#   0 mode (0 lines, 1 cylinders), colormap (-1 for the ramp blue to red), value range, radius range
#   1 cylinder: two points, value, color (-1 for none), radius (-1 for none), then translation,
#     quaternion (w first), scale and color of the instance. 2 the same for a line, then the color.
#   3 mode shape number, frequency, 12 real parts, 12 imaginary parts
#   4 mode number, amplitude, speed factor, fixed frequency, time, then 12 increments and the poses
#     of two bodies. The start poses are those of row 5.
#   5 start pose
#   10 numbers of nodes, rows, coordinates, triangles, solids, beams, sections
#   11 node: position, first row, number of rows; 12 row of Psi; 13 triangle; 14 solid: nodes and
#     stress operator; 15 beam: nodes, quaternion, stiffness, section (0 none, 1 circle, 2 rectangle)
#   16 state: quantity, scale, position and quaternion of the frame, coordinates
#   17 vertex: position, defined value, value; 18 triangle of vertices; 19 automatic range
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}/stub/chrono_vsg"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
plugins=$root/src/chrono_vsg/plugins
tr -d '\r' < "$plugins/ChForceNetworkVSG.cpp" | sed -n '/^vsg::vec4 ChForceNetworkVSG::MapColor/,/^}  \/\/ namespace vsg3d/p' | sed '$d' > "$out/network.inc"
# The plugins without their panels. The body state comes from the test.
tr -d '\r' < "$plugins/ChModalVisualizationVSG.cpp" | sed -e '/^class ChModalGuiComponentVSG/,/^};/d' -e '/AddGuiComponent/d' \
    -e 's/m_timer.GetTimeSeconds()/test_time/' > "$out/modal.inc"
tr -d '\r' < "$plugins/ChFfrfVisualizationVSG.cpp" | sed -e '/^class ChFfrfGuiComponentVSG/,/^};/d' -e '/AddGuiComponent/d' \
    -e 's/b\.body->Evaluate()\.q/test_q/; s/b\.body->GetFrame()/test_frame/; s/body->GetReducedModel()/data.model/' \
    -e 's/m_bodies.front().body->GetSystem()/(ChSystem*)nullptr/' > "$out/ffrf.inc"
cat > "$out/stub/chrono_vsg/ChVisualSystemVSG.h" <<'CPP'
#pragma once
#include "chrono/physics/ChSystem.h"
namespace chrono {
namespace vsg3d {
struct ChVisualSystemVSG {
    std::vector<ChSystem*> systems;
    std::vector<ChSystem*>& GetSystems() { return systems; }
    void AttachSystem(ChSystem* s) { systems.push_back(s); }
    bool IsInitialized() const { return false; }
    void BindItem(std::shared_ptr<ChPhysicsItem>) {}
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
cat > "$out/plugins.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <complex>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <random>
#include <sstream>
#include <vector>

#include "chrono/core/ChMatrix.h"
#include "chrono/assets/ChColormap.h"
#include "chrono/fea/ChFfrfBody.h"
#include "chrono/fea/ChFfrfReduction.h"
#include "chrono/physics/ChAssembly.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
static double test_time = 0;
static ChVectorDynamic<> test_q;
static ChFrame<> test_frame;
#define private public
#include "chrono_vsg/plugins/ChModalVisualizationVSG.h"
#include "chrono_vsg/plugins/ChFfrfVisualizationVSG.h"
#undef private
#include "modal.inc"
#include "ffrf.inc"

struct Row {
    explicit Row(int code) { std::cout << code; }
    ~Row() { std::cout << '\n'; }
    Row& operator()(double v) { std::cout << ',' << v; return *this; }
    Row& operator()(const ChVector3d& v) { return (*this)(v.x())(v.y())(v.z()); }
    Row& operator()(const ChQuaterniond& q) { return (*this)(q.e0())(q.e1())(q.e2())(q.e3()); }
};

namespace vsg {
struct vec3 {
    float x = 0, y = 0, z = 0;
    vec3() {}
    vec3(float a, float b, float c) : x(a), y(b), z(c) {}
    void set(float a, float b, float c) { x = a; y = b; z = c; }
    vec3 operator-(const vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    vec3 operator+(const vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    vec3 operator-() const { return {-x, -y, -z}; }
};
inline float length(const vec3& v) { return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z); }
struct vec4 {
    float r = 0, g = 0, b = 0, a = 0;
    vec4() {}
    vec4(float x, float y, float z, float w) : r(x), g(y), b(z), a(w) {}
};
struct quat {
    float x = 0, y = 0, z = 0, w = 1;
    quat() {}
    quat(float a, float b, float c, float d) : x(a), y(b), z(c), w(d) {}
    void set(float a, float b, float c, float d) { x = a; y = b; z = c; w = d; }
};
template <class T> struct Array : std::vector<T> {
    using std::vector<T>::vector;
    void dirty() {}
};
struct Count { unsigned instanceCount = 0, vertexCount = 0; };
}  // namespace vsg
class ChForceNetworkVSG {
  public:
    enum class Mode { LINES, CYLINDERS };
    void SetSegments(unsigned int, const float*, const float*, const float*, const float* = nullptr, const float* = nullptr);
    vsg::vec4 MapColor(float t) const;
    bool m_root = true;
    unsigned m_capacity = 100, m_num_segments = 0, m_num_dropped = 0;
    unsigned long long m_total_dropped = 0;
    Mode m_mode = Mode::CYLINDERS;
    bool m_use_colormap = true, m_map_radius = false;
    ChColormap::Type m_colormap_type = ChColormap::Type::JET;
    std::unique_ptr<ChColormap> m_colormap;
    ChColor m_color_min = ChColor(0, 0, 1), m_color_max = ChColor(1, 0, 0);
    double m_vmin = 0, m_vmax = 1, m_radius = 1e-3, m_rmin = 0, m_rmax = 0;
    vsg::Count cylinders, lines;
    vsg::Count *m_cylinders = &cylinders, *m_lines = &lines;
    template <class T> using Data = std::unique_ptr<vsg::Array<T>>;
    Data<vsg::vec3> m_translations{new vsg::Array<vsg::vec3>(100)}, m_scales{new vsg::Array<vsg::vec3>(100)};
    Data<vsg::quat> m_rotations{new vsg::Array<vsg::quat>(100)};
    Data<vsg::vec4> m_colors{new vsg::Array<vsg::vec4>(100)};
    Data<vsg::vec3> m_line_vertices{new vsg::Array<vsg::vec3>(200)}, m_line_colors{new vsg::Array<vsg::vec3>(200)};
};
#include "network.inc"

static std::mt19937 generator(7);
static double random(double low, double high) { return low + (high - low) * (generator() / 4294967296.0); }

static void network() {
    for (int c = 0; c < 4; c++) {
        ChForceNetworkVSG n;
        bool ramp = c == 1, lines = c == 3, explicit_values = c == 2;
        n.m_mode = lines ? ChForceNetworkVSG::Mode::LINES : ChForceNetworkVSG::Mode::CYLINDERS;
        n.m_use_colormap = !ramp;
        n.m_colormap_type = c == 3 ? ChColormap::Type::VIRIDIS : ChColormap::Type::JET;
        n.m_colormap = std::make_unique<ChColormap>(n.m_colormap_type);
        n.m_vmin = -2;
        n.m_vmax = c == 0 ? 3 : 1.5;
        n.m_radius = 0.05;
        n.m_map_radius = c == 1;
        n.m_rmin = 0.01;
        n.m_rmax = 0.07;
        Row(0)(!lines)(ramp ? -1 : (int)n.m_colormap_type)(n.m_vmin)(n.m_vmax)(n.m_map_radius ? n.m_rmin : n.m_radius)(n.m_map_radius ? n.m_rmax : n.m_radius);
        const int count = 12;
        std::vector<float> a, b, v, colors, radii;
        for (int i = 0; i < count; i++) {
            for (int k = 0; k < 3; k++) {
                a.push_back((float)random(-2, 2));
                b.push_back(i == 0 ? a.back() : i == 1 && k < 2 ? a.back() : (float)random(-2, 2));
                colors.push_back((float)random(0, 1));
            }
            v.push_back((float)random(-3, 4));
            radii.push_back((float)random(0.01, 0.2));
        }
        n.SetSegments(count, a.data(), b.data(), v.data(), explicit_values ? colors.data() : nullptr, explicit_values ? radii.data() : nullptr);
        for (int i = 0; i < count; i++) {
            Row r(lines ? 2 : 1);
            for (int k = 0; k < 3; k++) r(a[3 * i + k]);
            for (int k = 0; k < 3; k++) r(b[3 * i + k]);
            r(v[i]);
            for (int k = 0; k < 3; k++) r(explicit_values ? colors[3 * i + k] : -1);
            r(explicit_values ? radii[i] : -1);
            if (lines) {
                auto c = (*n.m_line_colors)[2 * i + 1];
                r(c.x)(c.y)(c.z);
            } else {
                auto t = (*n.m_translations)[i], s = (*n.m_scales)[i];
                auto q = (*n.m_rotations)[i];
                auto c = (*n.m_colors)[i];
                r(t.x)(t.y)(t.z)(q.w)(q.x)(q.y)(q.z)(s.x)(s.y)(s.z)(c.r)(c.g)(c.b);
            }
        }
    }
}

static void modal() {
    ChSystemNSC sys;
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (int i = 0; i < 2; i++) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetPos(ChVector3d(i, 0.5 * i, -0.2));
        b->SetRot(QuatFromAngleX(0.4 * i + 0.1) * QuatFromAngleZ(0.7));
        sys.AddBody(b);
        bodies.push_back(b);
        Row(5)(b->GetPos())(b->GetRot());
    }
    sys.Setup();
    ChMatrixDynamic<std::complex<double>> shapes(12, 3);
    ChVectorDynamic<double> frequency(3);
    for (int m = 0; m < 3; m++) {
        frequency(m) = 0.7 + m;
        for (int i = 0; i < 12; i++) shapes(i, m) = {random(-1, 1), m == 0 ? 0 : random(-1, 1)};
        Row r(3);
        r(m + 1)(frequency(m));
        for (int i = 0; i < 12; i++) r(shapes(i, m).real());
        for (int i = 0; i < 12; i++) r(shapes(i, m).imag());
    }
    vsg3d::ChModalVisualizationVSG view;
    view.AttachAssembly(sys.GetAssembly(), shapes, frequency);
    for (int i = 0; i < 12; i++) {
        view.SetMode(i % 5);
        view.SetAmplitude(i == 3 ? -1 : 0.2 + 0.1 * i);
        view.SetSpeedFactor(i == 4 ? -1 : 0.5 + 0.2 * i);
        view.SetFixedFrequency(i % 2);
        test_time = 0.13 * i;
        view.OnRender();
        Row r(4);
        r(i % 5)(i == 3 ? -1 : 0.2 + 0.1 * i)(i == 4 ? -1 : 0.5 + 0.2 * i)(i % 2)(test_time);
        for (auto& b : bodies) r(b->GetPos())(b->GetRot());
    }
}

static void ffrf() {
    using namespace chrono::fea;
    using D = vsg3d::ChFfrfVisualizationVSG::DataType;
    ChFfrfReductionResult data;
    // A tetrahedron pair with 3 rows for each node, and two beams with 6 rows.
    std::vector<ChVector3d> x = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.9, 1, 1.1}, {0.3, 0.3, 0.35}, {2, 0, 0}, {3, 0.2, 0}, {3.5, 1, 0.4}};
    const int n = (int)x.size(), nq = 5;
    data.reference_positions.resize(n, 3);
    unsigned rows = 0;
    for (int i = 0; i < n; i++) {
        data.reference_positions.row(i) = x[i].eigen().transpose();
        data.node_dof_offsets.push_back(rows);
        rows += i < 6 ? 3 : 6;
    }
    data.node_dof_offsets.push_back(rows);
    data.Psi.resize(rows, nq);
    for (unsigned i = 0; i < rows; i++)
        for (int j = 0; j < nq; j++) data.Psi(i, j) = random(-1, 1);
    data.model.Mbar.resize(nq, nq);
    data.surface = {{0, 2, 1}, {0, 1, 3}, {1, 2, 4}, {3, 4, 2}};
    for (std::array<unsigned, 4> ids : {std::array<unsigned, 4>{0, 1, 2, 5}, {1, 2, 4, 5}, {5, 3, 4, 2}}) {
        ChFfrfSolidRecovery s;
        s.element_index = (unsigned)data.solid_recovery.size();
        s.nodes = ids;
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 12; j++) s.stress(i, j) = random(-100, 100);
        data.solid_recovery.push_back(s);
    }
    for (int k = 0; k < 2; k++) {
        ChFfrfBeamRecovery b;
        b.element_index = k;
        b.node_a = 6 + k;
        b.node_b = 7 + k;
        ChMatrix33<> axes;
        axes.SetFromAxisX(x[7 + k] - x[6 + k], ChVector3d(0, 1, 0));
        b.reference_rotation = axes.GetQuaternion();
        for (int i = 0; i < 12; i++)
            for (int j = 0; j <= i; j++) b.stiffness(i, j) = b.stiffness(j, i) = random(-10, 10);
        if (k == 1) b.section_shape = chrono_types::make_shared<ChBeamSectionShapeRectangular>(0.05, 0.08);
        data.beam_recovery.push_back(b);
    }
    const int sections = 4;
    Row(10)(n)(rows)(nq)((double)data.surface.size())((double)data.solid_recovery.size())((double)data.beam_recovery.size())(sections);
    for (int i = 0; i < n; i++) Row(11)(x[i])(data.node_dof_offsets[i])(data.node_dof_offsets[i + 1] - data.node_dof_offsets[i]);
    for (unsigned i = 0; i < rows; i++) {
        Row r(12);
        for (int j = 0; j < nq; j++) r(data.Psi(i, j));
    }
    for (auto& t : data.surface) Row(13)(t[0])(t[1])(t[2]);
    for (auto& s : data.solid_recovery) {
        Row r(14);
        for (int i = 0; i < 4; i++) r(s.nodes[i]);
        for (int i = 0; i < 6; i++)
            for (int j = 0; j < 12; j++) r(s.stress(i, j));
    }
    for (auto& b : data.beam_recovery) {
        Row r(15);
        r(b.node_a)(b.node_b)(b.reference_rotation);
        for (int i = 0; i < 12; i++)
            for (int j = 0; j < 12; j++) r(b.stiffness(i, j));
        r(b.section_shape ? 2 : 0)(b.section_shape ? 0.05 : 0)(b.section_shape ? 0.08 : 0);
    }
    vsg3d::ChVisualSystemVSG visual;
    vsg3d::ChFfrfVisualizationVSG view;
    view.m_vsys = &visual;
    view.SetBeamResolution(sections);
    test_q.setZero(nq);
    // The plugin uses the body only through the state of the test.
    auto holder = std::make_shared<int>();
    view.AddBody(std::shared_ptr<ChFfrfBody>(holder, reinterpret_cast<ChFfrfBody*>(holder.get())), data);
    auto mesh = view.m_bodies[0].trimesh;
    for (auto& t : mesh->GetIndicesVertices()) Row(18)(t.x())(t.y())(t.z());
    for (int type = 0; type < 9; type++) {
        double scale = type % 3 == 1 ? 2.5 : 1;
        for (int j = 0; j < nq; j++) test_q(j) = random(-0.05, 0.05);
        test_frame = ChFrame<>(ChVector3d(random(-1, 1), random(-1, 1), random(-1, 1)), QuatFromAngleZ(random(-3, 3)) * QuatFromAngleX(random(-3, 3)));
        view.SetDataType((D)type);
        view.SetDeformationScale(scale);
        view.OnRender();
        {
            Row r(16);
            r(type)(scale)(test_frame.GetPos())(test_frame.GetRot());
            for (int j = 0; j < nq; j++) r(test_q(j));
        }
        for (size_t i = 0; i < mesh->GetCoordsVertices().size(); i++) {
            double v = view.m_bodies[0].values[i];
            Row(17)(mesh->GetCoordsVertices()[i])(!std::isnan(v))(std::isnan(v) ? 0 : v);
        }
        Row(19)(view.GetColormapRange()[0])(view.GetColormapRange()[1]);
    }
}

int main(int, char** argv) {
    SetChronoDataPath(argv[1]);
    std::cout << std::setprecision(17);
    network();
    modal();
    ffrf();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_VSG -I"$out/stub" \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$out/plugins.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/plugins"
"$out/plugins" "$root/data/" > "$out/cpp.csv"
