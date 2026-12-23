#!/usr/bin/env bash
# Host reference for the drawing rules of ChDemVisualizationVSG: the force
# network, the region filter and the values of the two predefined colour
# callbacks. No VSG, CUDA compiler or device required: the generator extracts
# UpdateNetwork, InRegion, the network and region setters and both GetColor
# functions from ChDemVisualizationVSG.cpp and compiles them with g++ on small
# classes with the same members. ChVector3 is a template with the operations
# of chrono/core/ChVector3.h that the functions use; the network renderer
# records its input.
# Run: dem-view.sh BUILD OUT   (BUILD is unused)
# Rows of dem-view.csv, one scene per row of kind 0:
# 0, coloring, vmin, vmax, threshold, relative, radius mode (0 constant,
#    1 scaled), radius, rmin, rmax, fmin, fmax, slab, point, normal, half,
#    box, min, max, grain radius, mu of pairs, mu of boundaries
# 1, grain position
# 2, particle, partner, boundary, normal, tangential force, displacement
# 3, first point, second point, value, radius (-1 for the common radius)
# 4, contacts, drawn, range, common radius
# 5, position, up, height, velocity, speed, |x|, |y|, |z|
set -euo pipefail
root=$(cd "$(dirname "$0")/../../.." && pwd)
out=${2:?Provide the output directory}
mkdir -p "$out"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/dem-view.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source=$root/src/chrono_dem/visualization/ChDemVisualizationVSG.cpp
body() { sed -n "/^$1/,/^}/p" "$source"; }
{
    for f in 'SetNetworkColoring(' 'SetNetworkRadius(double radius)' 'SetNetworkRadius(double rmin' \
        'SetNetworkForceThreshold(' 'SetRegionSlab(' 'SetRegionBox(' 'UpdateNetwork('; do
        body "void ChDemVisualizationVSG::$f"
    done
    body 'bool ChDemVisualizationVSG::InRegion('
    body 'ChColor ParticleHeightColorCallback::GetColor('
    body 'ChColor ParticleVelocityColorCallback::GetColor('
} > "$tmp/view.inc"
test "$(grep -c '^}' "$tmp/view.inc")" -eq 10
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <limits>
#include <memory>
#include <vector>
template <class R> struct ChVector3 {
    R d[3] = {0, 0, 0};
    ChVector3() {}
    ChVector3(R x, R y, R z) : d{x, y, z} {}
    template <class S> explicit ChVector3(const ChVector3<S>& v) : d{(R)v.x(), (R)v.y(), (R)v.z()} {}
    R x() const { return d[0]; }
    R y() const { return d[1]; }
    R z() const { return d[2]; }
    ChVector3 operator-(const ChVector3& o) const { return {d[0] - o.d[0], d[1] - o.d[1], d[2] - o.d[2]}; }
    ChVector3 operator+(const ChVector3& o) const { return {d[0] + o.d[0], d[1] + o.d[1], d[2] + o.d[2]}; }
    ChVector3 operator*(R s) const { return {d[0] * s, d[1] * s, d[2] * s}; }
    R Length() const { return std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]); }
    ChVector3 GetNormalized() const {
        R l = Length();
        if (l < std::numeric_limits<R>::min()) return {1, 0, 0};
        return *this * (1 / l);
    }
};
using ChVector3d = ChVector3<double>;
using ChVector3f = ChVector3<float>;
template <class A, class B> A Vdot(const ChVector3<A>& a, const ChVector3<B>& b) {
    return (A)((a.x() * b.x()) + (a.y() * b.y()) + (a.z() * b.z()));
}
struct ChVector2d {
    double a = 0, b = 0;
    ChVector2d() {}
    ChVector2d(double x, double y) : a(x), b(y) {}
    double x() const { return a; }
    double y() const { return b; }
};
struct ChAABB { ChVector3d min, max; };
struct ChColor { double value; };
struct ChColormap {
    enum class Type { JET };
    ChColor Get(double v, double, double) const { return {v}; }
};
struct ChSystemDem {
    struct Contact {
        unsigned int particle, partner; bool boundary;
        ChVector3f normal_force, tangential_force, tangential_displacement;
    };
    std::vector<Contact> list; float radius = 0, mu_pair = 0, mu_wall = 0;
    bool GetContacts(std::vector<Contact>& c) const { c = list; return true; }
    float GetParticleRadius() const { return radius; }
    float GetStaticFrictionCoeff_SPH2SPH() const { return mu_pair; }
    float GetStaticFrictionCoeff_SPH2WALL() const { return mu_wall; }
};
namespace vsg3d {
struct ChForceNetworkVSG {
    enum class Mode { LINES, CYLINDERS };
    double lo = 0, hi = 0, radius = 0;
    void SetMode(Mode) {}
    void SetVisibility(bool) {}
    void SetColormap(ChColormap::Type) {}
    void SetColorRamp(const ChColor&, const ChColor&) {}
    void SetValueRange(double a, double b) { lo = a; hi = b; }
    void SetRadius(double r) { radius = r; }
    void SetSegments(unsigned n, const float* a, const float* b, const float* v, const float*, const float* r) {
        for (unsigned i = 0; i < n; i++) {
            std::printf("3");
            for (int k = 0; k < 3; k++) std::printf(",%.9g", a[3 * i + k]);
            for (int k = 0; k < 3; k++) std::printf(",%.9g", b[3 * i + k]);
            std::printf(",%.9g,%.9g\n", v[i], r ? r[i] : -1.f);
        }
    }
};
}
struct ChDemVisualizationVSG {
    enum class NetworkColoring { NORMAL_FORCE, COULOMB_RATIO, TANGENTIAL_DISPLACEMENT };
    void SetNetworkColoring(NetworkColoring quantity, double vmin, double vmax);
    void SetNetworkRadius(double radius);
    void SetNetworkRadius(double rmin, double rmax, double fmin, double fmax);
    void SetNetworkForceThreshold(double threshold, bool relative);
    void SetRegionSlab(const ChVector3d& point, const ChVector3d& normal, double half_thickness);
    void SetRegionBox(const ChAABB& box);
    bool InRegion(const ChVector3d& p) const;
    void UpdateNetwork();
    const ChColormap& GetColormap() const { return map; }
    ChColormap map;
    ChSystemDem* m_sysDEM = nullptr;
    std::vector<ChVector3f> m_pos;
    std::unique_ptr<vsg3d::ChForceNetworkVSG> m_network = std::make_unique<vsg3d::ChForceNetworkVSG>();
    bool m_network_visible = true;
    vsg3d::ChForceNetworkVSG::Mode m_network_mode = vsg3d::ChForceNetworkVSG::Mode::CYLINDERS;
    NetworkColoring m_coloring = NetworkColoring::NORMAL_FORCE;
    std::array<ChVector2d, 3> m_ranges;
    bool m_use_colormap = true;
    ChColormap::Type m_network_colormap_type = ChColormap::Type::JET;
    ChColor m_color_min, m_color_max;
    double m_radius = 0; bool m_scale_radius = false;
    double m_rmin = 0, m_rmax = 0, m_fmin = 0, m_fmax = 0, m_threshold = 0;
    bool m_relative_threshold = false;
    ChVector2d m_current_range;
    unsigned int m_num_contacts = 0, m_num_contacts_drawn = 0;
    bool m_contacts_warning = false, m_use_slab = false;
    ChVector3d m_slab_point, m_slab_normal; double m_slab_half_thickness = 0;
    bool m_use_box = false; ChAABB m_box;
    std::vector<ChSystemDem::Contact> m_contacts;
    std::vector<float> m_points1, m_points2, m_values, m_radii;
};
struct ParticleHeightColorCallback {
    ChColor GetColor(unsigned int n) const;
    ChDemVisualizationVSG* m_vsys; const ChVector3f* pos; double m_hmin, m_hmax; ChVector3d m_up;
};
struct ParticleVelocityColorCallback {
    enum class Component { X, Y, Z, NORM };
    ChColor GetColor(unsigned int n) const;
    ChDemVisualizationVSG* m_vsys; const ChVector3f* vel; double m_vmin, m_vmax; Component m_component;
};
#include "view.inc"

static unsigned state = 12345;
static double uniform(double a, double b) {
    state = state * 1664525u + 1013904223u;
    return a + (b - a) * ((state >> 8) / 16777216.0);
}
static ChVector3f vec(double s) { return ChVector3f((float)uniform(-s, s), (float)uniform(-s, s), (float)uniform(-s, s)); }
template <class R> static void put(const ChVector3<R>& v) { for (R x : v.d) std::printf(",%.17g", (double)x); }

int main() {
    using C = ChDemVisualizationVSG::NetworkColoring;
    for (int scene = 0; scene < 24; scene++) {
        ChSystemDem dem;
        ChDemVisualizationVSG vis;
        vis.m_sysDEM = &dem;
        const int coloring = scene % 3;
        const bool ranged = scene % 4 == 1, relative = scene % 5 == 2, scaled = scene % 2 == 1;
        const double lo = ranged ? 0.1 : (coloring == 1 ? 0 : 0), hi = ranged ? 2.5 : (coloring == 1 ? 1 : 0);
        const double threshold = scene % 3 == 0 ? 0 : relative ? 0.8 : 1.5;
        const double radius = scene % 4 == 0 ? 0 : 0.013, rmin = 0.001, rmax = 0.02, fmin = scene % 7 == 3 ? 2 : 0.5, fmax = scene % 7 == 3 ? 2 : 4;
        const bool slab = scene % 6 >= 4, box = scene % 6 == 3 || scene % 6 == 5;
        const ChVector3d point(0.1, 0.2, 0.3), normal(1, 2, -0.5);
        const ChAABB region{{-0.7, -0.8, -0.9}, {0.9, 0.6, 0.8}};
        dem.radius = 0.05f;
        dem.mu_pair = scene == 4 ? 0.f : 0.3f;
        dem.mu_wall = 0.45f;
        vis.SetNetworkColoring((C)coloring, lo, hi);
        vis.SetNetworkRadius(radius);
        if (scaled) vis.SetNetworkRadius(rmin, rmax, fmin, fmax);
        vis.SetNetworkForceThreshold(threshold, relative);
        if (slab) vis.SetRegionSlab(point, normal, 0.6);
        if (box) vis.SetRegionBox(region);
        std::printf("0,%d,%.17g,%.17g,%.17g,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d", coloring, lo, hi, threshold, relative, scaled, radius, rmin, rmax, fmin, fmax, slab);
        put(point);
        put(normal);
        std::printf(",%.17g,%d", 0.6, box);
        put(region.min);
        put(region.max);
        std::printf(",%.17g,%.17g,%.17g\n", (double)dem.radius, (double)dem.mu_pair, (double)dem.mu_wall);
        for (int i = 0; i < 10; i++) {
            vis.m_pos.push_back(vec(1));
            std::printf("1");
            put(vis.m_pos.back());
            std::printf("\n");
        }
        // Scene 23 has no contacts: the range falls back to [0, 1].
        for (int i = 0; i < (scene == 23 ? 0 : 20); i++) {
            ChSystemDem::Contact c;
            c.particle = i % 9;
            c.boundary = i % 4 == 3;
            c.partner = c.boundary ? i % 6 : c.particle + 1;
            c.normal_force = i == 5 ? ChVector3f() : vec(3);
            c.tangential_force = vec(1);
            c.tangential_displacement = vec(1e-3);
            dem.list.push_back(c);
            std::printf("2,%u,%u,%d", c.particle, c.partner, c.boundary);
            put(c.normal_force);
            put(c.tangential_force);
            put(c.tangential_displacement);
            std::printf("\n");
        }
        vis.UpdateNetwork();
        std::printf("4,%u,%u,%.17g,%.17g,%.17g\n", vis.m_num_contacts, vis.m_num_contacts_drawn, vis.m_network->lo, vis.m_network->hi, vis.m_network->radius);
    }
    ChDemVisualizationVSG vis;
    for (int i = 0; i < 60; i++) {
        const ChVector3f pos = vec(3), vel = vec(5);
        const ChVector3d up(uniform(-1, 1), uniform(-1, 1), uniform(-1, 1));
        std::printf("5");
        put(pos);
        put(up);
        ParticleHeightColorCallback h{&vis, &pos, 0, 1, up};
        std::printf(",%.17g", h.GetColor(0).value);
        put(vel);
        using K = ParticleVelocityColorCallback::Component;
        for (K k : {K::NORM, K::X, K::Y, K::Z}) {
            ParticleVelocityColorCallback v{&vis, &vel, 0, 1, k};
            std::printf(",%.17g", v.GetColor(0).value);
        }
        std::printf("\n");
    }
}
CPP
g++ -std=c++17 -O0 -ffp-contract=off -I"$tmp" -o "$tmp/reference" "$tmp/reference.cpp"
"$tmp/reference" > "$out/dem-view.csv"
