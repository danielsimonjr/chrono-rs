#!/usr/bin/env bash
# bash sph-problem.sh BUILD OUT   (shared Chrono_core build)
# Reference particle and boundary-marker grids of ChFsiProblemSPH. The generator cuts the REAL member functions out
# of src/chrono_fsi/sph/ChFsiProblemSPH.cpp with sed and compiles them unchanged inside stand-in classes that hold
# only the members they read:
#   ChFsiProblemSPH::Initialize, InsidePoint, ChFsiProblemSPH::ProcessBody,
#   ChFsiProblemCartesian::Construct (box and height map), AddBoxContainer, Snap2Grid, Grid2Point,
#   ChFsiProblemCylindrical::Construct, AddCylindricalContainer, Snap2Grid, Grid2Point.
# The stand-in SPH system records the positions that Initialize hands to AddSPHParticle and AddBCEBoundary and the
# computational domain it sets. The stand-in STB returns the gray levels of the case instead of reading an image
# file. The file itself cannot be included, because it includes the CUDA data manager.
# The C++ keeps the grid points in hash sets; the rows list them sorted by grid coordinate.
# Rows (first field is the tag; c is the case number):
#   1 c, grid (0 Cartesian, 1 cylindrical), spacing, layers
#   2 c, op, ...      0 box Construct (sx, sy, sz, px, py, pz, flags), 1 AddBoxContainer (same),
#                     2 height map (columns, rows, length, width, h0, h1, depth, uniform, px, py, pz, flags),
#                     3 cylinder Construct (r inner, r outer, height, px, py, pz, flags), 4 AddCylindricalContainer
#                     (same), 5 SetComputationalDomain (min, max, bc x, y, z), 6 ProcessBody (body position,
#                     quaternion e0..e3), followed by its shapes (4) and body BCE points (5)
#   3 c, gray levels of the height map in reading order
#   4 c, kind (0 sphere, 1 box, 2 cylinder), position, quaternion, a, b, c (radius | dims | radius, length)
#   5 c, x, y, z       a BCE point of the body (absolute)
#   6 c, removed       particles that ProcessBody removed
#   7 c, num sph, num bce, offset sph, offset bce, sph aabb min, max, aabb min, max, domain min, max, bc x, y, z
#   8 c, i, j, k, x, y, z   SPH particles (grid point and the position that Initialize passed on)
#   9 c, i, j, k, x, y, z   boundary markers
#   10 c, x, y, z, i, j, k  Snap2Grid
#   11 c, i, j, k, x, y, z  Grid2Point
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
src="$root/src/chrono_fsi/sph/ChFsiProblemSPH.cpp"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
{
cat <<'CPP'
#include <algorithm>
#include <cmath>
#include <cassert>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChMatrix.h"
#include "chrono/core/ChVector2.h"
#include "chrono/geometry/ChGeometry.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystem.h"
#include "chrono/utils/ChBodyGeometry.h"
#undef CHRONO_FEA  // the FEA pruning of Initialize is not exercised
using std::cout;
using std::cerr;
using std::endl;
namespace chrono { namespace fsi { namespace sph {
enum class BCType { NONE, PERIODIC, INLET_OUTLET };
struct BoundaryConditions { BCType x, y, z; };
constexpr BoundaryConditions BC_NONE = {BCType::NONE, BCType::NONE, BCType::NONE};
namespace BoxSide { enum Enum { NONE = 0, X_POS = 1, X_NEG = 2, Y_POS = 4, Y_NEG = 8, Z_POS = 16, Z_NEG = 32, ALL = 0xFFFF }; }
namespace CylSide { enum Enum { NONE = 0, SIDE_INT = 1, SIDE_EXT = 2, Z_NEG = 4, Z_POS = 8, ALL = 0xFFFF }; }
// Gray levels of the current case in place of an image file.
struct STB {
    static std::vector<unsigned short> levels;
    static int columns, rows;
    bool ReadFromFile(const std::string&, int) { return true; }
    int GetWidth() const { return columns; }
    int GetHeight() const { return rows; }
    int GetRange() const { return 65535; }
    unsigned short Gray(int i, int j) const { return levels.at(size_t(j) * columns + i); }
};
std::vector<unsigned short> STB::levels;
int STB::columns = 0, STB::rows = 0;
struct FsiBody { std::shared_ptr<ChBody> body; std::shared_ptr<utils::ChBodyGeometry> geometry; };
class ChFsiFluidSystemSPH {
  public:
    struct FsiSphBody { std::shared_ptr<FsiBody> fsi_body; std::vector<ChVector3d> bce; bool check_embedded = true; };
    struct ParticlePropertiesCallback { virtual ~ParticlePropertiesCallback() {} virtual void set(const ChFsiFluidSystemSPH&, const ChVector3d&) {} };
    std::vector<FsiSphBody> m_bodies;
    int layers = 3;
    std::vector<ChVector3d> sph, bce;
    ChAABB domain;
    BoundaryConditions bc = BC_NONE;
    int GetNumBCELayers() const { return layers; }
    void AddSPHParticle(const ChVector3d& p, std::shared_ptr<ParticlePropertiesCallback>) { sph.push_back(p); }
    void AddBCEBoundary(const std::vector<ChVector3d>& p, const ChFramed& frame) {
        for (const auto& v : p) bce.push_back(frame.TransformPointLocalToParent(v));
    }
    void SetComputationalDomain(const ChAABB& aabb, BoundaryConditions b) { domain = aabb; bc = b; }
};
struct ChFsiSystemSPH { void Initialize() {} };
struct ChFsiSplashsurfSPH { void SetParticleRadius(double) {} };
class ChFsiProblemSPH {
  public:
    struct CoordHash {
        std::size_t operator()(const ChVector3i& p) const noexcept { return std::hash<int>()(p.x() * 73856093 ^ p.y() * 19349663 ^ p.z() * 83492791); }
    };
    typedef std::unordered_set<ChVector3i, CoordHash> GridPoints;
    explicit ChFsiProblemSPH(double spacing) : m_spacing(spacing) {
        m_ground->SetFixed(true);
    }
    virtual ~ChFsiProblemSPH() {}
    virtual ChVector3i Snap2Grid(const ChVector3d& point) = 0;
    virtual ChVector3d Grid2Point(const ChVector3i& p) = 0;
    void Initialize();
    void ProcessBody(ChFsiFluidSystemSPH::FsiSphBody& b);
    int ProcessBodyMesh(ChFsiFluidSystemSPH::FsiSphBody&, ChTriangleMeshConnected, const ChVector3d&) { return 0; }
    void SetComputationalDomain(const ChAABB& aabb, BoundaryConditions bc_type) { m_domain_aabb = aabb; m_bc_type = bc_type; }
    std::shared_ptr<ChFsiFluidSystemSPH> m_sysSPH = std::make_shared<ChFsiFluidSystemSPH>();
    std::shared_ptr<ChFsiSystemSPH> m_sysFSI = std::make_shared<ChFsiSystemSPH>();
    ChSystem* m_sysMBS = nullptr;
    std::shared_ptr<ChFsiSplashsurfSPH> m_splashsurf = std::make_shared<ChFsiSplashsurfSPH>();
    std::shared_ptr<ChFsiFluidSystemSPH::ParticlePropertiesCallback> m_props_cb;
    double m_spacing;
    std::shared_ptr<ChBody> m_ground = std::make_shared<ChBody>();
    GridPoints m_sph, m_bce;
    ChVector3d m_offset_sph = VNULL, m_offset_bce = VNULL;
    ChAABB m_domain_aabb;
    BoundaryConditions m_bc_type = BC_NONE;
    ChAABB m_sph_aabb;
    bool m_verbose = false;
    bool m_initialized = false;
};
class ChFsiProblemCartesian : public ChFsiProblemSPH {
  public:
    explicit ChFsiProblemCartesian(double spacing) : ChFsiProblemSPH(spacing) {}
    void Construct(const ChVector3d& box_size, const ChVector3d& pos, int side_flags);
    void Construct(const std::string& heightmap_file, double length, double width, const ChVector2d& height_range, double depth, bool uniform_depth,
                   const ChVector3d& pos, int side_flags);
    size_t AddBoxContainer(const ChVector3d& box_size, const ChVector3d& pos, int side_flags);
    ChVector3i Snap2Grid(const ChVector3d& point) override;
    ChVector3d Grid2Point(const ChVector3i& p) override;
};
class ChFsiProblemCylindrical : public ChFsiProblemSPH {
  public:
    ChFsiProblemCylindrical(double spacing, ChSystem* sys);
    void Construct(double radius_inner, double radius_outer, double height, const ChVector3d& pos, int side_flags);
    size_t AddCylindricalContainer(double radius_inner, double radius_outer, double height, const ChVector3d& pos, int side_flags);
    ChVector3i Snap2Grid(const ChVector3d& point) override;
    ChVector3d Grid2Point(const ChVector3i& p) override;
};
CPP
sed -n '/^void ChFsiProblemSPH::Initialize() {/,/^void ChFsiProblemSPH::PrintStats() const {/p' "$src" | sed '$d'
sed -n '/^bool InsidePoint(/,/^\/\/ Offsets for the 6 neighbors/p' "$src" | sed '$d'
sed -n '/^void ChFsiProblemCartesian::Construct(const ChVector3d& box_size/,/^ChFsiProblemWavetank::ChFsiProblemWavetank(/p' "$src" | sed '$d'
sed -n '/^ChFsiProblemCylindrical::ChFsiProblemCylindrical(/,/^}  \/\/ end namespace sph/p' "$src" | sed 's/ : ChFsiProblemSPH(spacing, sys) {}/ : ChFsiProblemSPH(spacing) {}/'
cat <<'CPP'
}}
using namespace chrono;
using namespace chrono::fsi::sph;
static std::ofstream csv;
static void row(int tag, int c, std::initializer_list<double> v) {
    csv << tag << ',' << c;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static void v3(std::vector<double>& r, const ChVector3d& v) { r.push_back(v.x()); r.push_back(v.y()); r.push_back(v.z()); }
static void rowv(int tag, int c, const std::vector<double>& v) {
    csv << tag << ',' << c;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
typedef std::tuple<int, int, int, double, double, double> Entry;
static void dump(int tag, int c, const ChFsiProblemSPH::GridPoints& set, const std::vector<ChVector3d>& pos) {
    std::vector<Entry> e;
    size_t i = 0;
    for (const auto& p : set) {
        e.emplace_back(p.x(), p.y(), p.z(), pos[i].x(), pos[i].y(), pos[i].z());
        ++i;
    }
    std::sort(e.begin(), e.end());
    for (const auto& t : e) row(tag, c, {double(std::get<0>(t)), double(std::get<1>(t)), double(std::get<2>(t)), std::get<3>(t), std::get<4>(t), std::get<5>(t)});
}
static void finish(int c, ChFsiProblemSPH& p) {
    p.Initialize();
    auto& s = *p.m_sysSPH;
    std::vector<double> r = {double(s.sph.size()), double(s.bce.size())};
    v3(r, p.m_offset_sph); v3(r, p.m_offset_bce); v3(r, p.m_sph_aabb.min); v3(r, p.m_sph_aabb.max);
    ChAABB all = p.m_sph_aabb;
    for (const auto& v : s.bce) all += v;
    v3(r, all.min); v3(r, all.max); v3(r, s.domain.min); v3(r, s.domain.max);
    r.push_back(double(s.bc.x)); r.push_back(double(s.bc.y)); r.push_back(double(s.bc.z));
    rowv(7, c, r);
    dump(8, c, p.m_sph, s.sph);
    dump(9, c, p.m_bce, s.bce);
}
// The height map reads pixel ceil(x / dx) for its last column and row; stop before a case that would read past the image.
static void check_last(double length, int n_pixels, double spacing) {
    int N = (int)std::round(length / spacing);
    double D = length / N, d = length / (n_pixels - 1);
    for (int I = 1; I <= N; I++)
        if ((int)std::ceil(I * D / d) > n_pixels - 1) throw std::runtime_error("height map case reads past the image");
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    int c = 0;
    auto cart = [&](double d, int layers) {
        auto p = std::make_unique<ChFsiProblemCartesian>(d);
        p->m_sysSPH->layers = layers;
        row(1, c, {0.0, d, double(layers)});
        return p;
    };
    auto cyl = [&](double d, int layers) {
        auto p = std::make_unique<ChFsiProblemCylindrical>(d, nullptr);
        p->m_sysSPH->layers = layers;
        row(1, c, {1.0, d, double(layers)});
        return p;
    };
    auto box = [&](ChFsiProblemCartesian& p, int op, ChVector3d s, ChVector3d pos, int flags) {
        row(2, c, {double(op), s.x(), s.y(), s.z(), pos.x(), pos.y(), pos.z(), double(flags)});
        if (op == 0) p.Construct(s, pos, flags); else p.AddBoxContainer(s, pos, flags);
    };
    auto ring = [&](ChFsiProblemCylindrical& p, int op, double ri, double ro, double h, ChVector3d pos, int flags) {
        row(2, c, {double(op), ri, ro, h, pos.x(), pos.y(), pos.z(), double(flags)});
        if (op == 3) p.Construct(ri, ro, h, pos, flags); else p.AddCylindricalContainer(ri, ro, h, pos, flags);
    };
    auto domain = [&](ChFsiProblemSPH& p, ChVector3d lo, ChVector3d hi, BoundaryConditions bc) {
        row(2, c, {5.0, lo.x(), lo.y(), lo.z(), hi.x(), hi.y(), hi.z(), double(bc.x), double(bc.y), double(bc.z)});
        p.SetComputationalDomain(ChAABB(lo, hi), bc);
    };
    auto hmap = [&](ChFsiProblemCartesian& p, int cols, int rows, unsigned seed, double length, double width, ChVector2d range, double depth, bool uniform,
                    ChVector3d pos, int flags) {
        check_last(length, cols, p.m_spacing);
        check_last(width, rows, p.m_spacing);
        STB::columns = cols;
        STB::rows = rows;
        STB::levels.clear();
        std::vector<double> lv;
        for (int i = 0; i < cols * rows; i++) {
            seed = seed * 1103515245u + 12345u;
            unsigned short g = (unsigned short)((seed >> 8) & 0xFFFF);
            if (i == 3) g = 0;
            if (i == 5) g = 65535;
            STB::levels.push_back(g);
            lv.push_back(g);
        }
        row(2, c, {2.0, double(cols), double(rows), length, width, range[0], range[1], depth, double(uniform), pos.x(), pos.y(), pos.z(), double(flags)});
        rowv(3, c, lv);
        p.Construct("levels", length, width, range, depth, uniform, pos, flags);
    };
    auto body = [&](ChFsiProblemSPH& p, ChVector3d pos, ChQuaterniond q, std::shared_ptr<utils::ChBodyGeometry> g, const std::vector<ChVector3d>& bce) {
        row(2, c, {6.0, pos.x(), pos.y(), pos.z(), q.e0(), q.e1(), q.e2(), q.e3()});
        for (const auto& s : g->coll_spheres) row(4, c, {0.0, s.pos.x(), s.pos.y(), s.pos.z(), 1.0, 0.0, 0.0, 0.0, s.radius, 0.0, 0.0});
        for (const auto& s : g->coll_boxes)
            row(4, c, {1.0, s.pos.x(), s.pos.y(), s.pos.z(), s.rot.e0(), s.rot.e1(), s.rot.e2(), s.rot.e3(), s.dims.x(), s.dims.y(), s.dims.z()});
        for (const auto& s : g->coll_cylinders)
            row(4, c, {2.0, s.pos.x(), s.pos.y(), s.pos.z(), s.rot.e0(), s.rot.e1(), s.rot.e2(), s.rot.e3(), s.radius, s.length, 0.0});
        for (const auto& b : bce) row(5, c, {b.x(), b.y(), b.z()});
        auto fb = std::make_shared<FsiBody>();
        fb->body = std::make_shared<ChBody>();
        fb->body->SetPos(pos);
        fb->body->SetRot(q);
        fb->geometry = g;
        ChFsiFluidSystemSPH::FsiSphBody b;
        b.fsi_body = fb;
        b.bce = bce;
        size_t before = p.m_sph.size();
        p.ProcessBody(b);
        row(6, c, {double(before - p.m_sph.size())});
    };
    using namespace BoxSide;
    // 0: block of fluid in an open-top box
    { auto p = cart(0.1, 2); box(*p, 0, {0.5, 0.3, 0.4}, {1, 0.5, 0.2}, ALL & ~Z_POS); finish(c, *p); ++c; }
    // 1-6: one container side at a time, around a smaller block
    for (int bit = 0; bit < 6; bit++) {
        auto p = cart(0.05, 1 + bit % 3);
        box(*p, 0, {0.3, 0.2, 0.1}, {0, 0, 0}, NONE);
        box(*p, 1, {0.4, 0.25, 0.2}, {0.1, -0.05, -0.02}, 1 << bit);
        finish(c, *p);
        ++c;
    }
    // 7: every side, with an explicit periodic domain
    { auto p = cart(0.05, 3); box(*p, 0, {0.2, 0.15, 0.1}, {0.3, 0.2, 0.1}, ALL);
      domain(*p, {-0.5, -0.5, -0.5}, {1.5, 1.0, 0.75}, {BCType::PERIODIC, BCType::NONE, BCType::INLET_OUTLET}); finish(c, *p); ++c; }
    // 8-10: height maps (uniform depth with every side; variable depth with three sides; reversed range and a bottom)
    { auto p = cart(0.05, 2); hmap(*p, 6, 5, 7u, 0.5, 0.4, {0.1, 0.3}, 0.2, true, {0.25, 0.2, 0}, ALL); finish(c, *p); ++c; }
    { auto p = cart(0.05, 3); hmap(*p, 5, 6, 11u, 0.4, 0.5, {0.05, 0.25}, 0.15, false, {1, -1, 0.5}, X_NEG | Y_POS | Z_NEG); finish(c, *p); ++c; }
    { auto p = cart(0.04, 1); hmap(*p, 3, 3, 23u, 0.24, 0.16, {0.2, -0.1}, 0.08, true, {0, 0, 0}, Z_NEG); finish(c, *p); ++c; }
    // 11: filled cylinder in a closed container
    using namespace CylSide;
    { auto p = cyl(0.1, 2); ring(*p, 3, 0.0, 0.3, 0.2, {0.1, 0.2, 0.3}, CylSide::ALL); finish(c, *p); ++c; }
    // 12: annulus with an interior wall and a bottom
    { auto p = cyl(0.1, 3); ring(*p, 3, 0.2, 0.4, 0.1, {0, 0, 0}, SIDE_INT | CylSide::Z_NEG); finish(c, *p); ++c; }
    // 13: annulus without walls, then a separate container and a given domain
    { auto p = cyl(0.05, 2); ring(*p, 3, 0.1, 0.2, 0.1, {0, 0, 0}, CylSide::NONE);
      ring(*p, 4, 0.12, 0.22, 0.12, {0.01, 0, -0.02}, SIDE_EXT | CylSide::Z_POS | SIDE_INT);
      domain(*p, {-1, -1, -1}, {1, 1, 1}, {BCType::NONE, BCType::PERIODIC, BCType::NONE}); finish(c, *p); ++c; }
    // 14: a rotated body with a sphere, a box and a cylinder inside a block
    { auto p = cart(0.05, 2); box(*p, 0, {0.6, 0.5, 0.4}, {0, 0, 0}, BoxSide::Z_NEG);
      auto g = std::make_shared<utils::ChBodyGeometry>();
      g->coll_spheres.push_back(utils::ChBodyGeometry::SphereShape({0.1, 0.05, 0.02}, 0.0637));
      g->coll_boxes.push_back(utils::ChBodyGeometry::BoxShape(ChVector3d(-0.08, 0.02, 0.01), QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()), ChVector3d(0.11, 0.07, 0.093)));
      g->coll_cylinders.push_back(utils::ChBodyGeometry::CylinderShape(ChVector3d(0.0, -0.1, -0.03), QuatFromAngleX(0.7), 0.041, 0.13));
      std::vector<ChVector3d> bce;
      for (int i = 0; i < 8; i++) bce.push_back(ChVector3d(i & 1 ? 0.45 : -0.21, i & 2 ? 0.33 : -0.27, i & 4 ? 0.36 : 0.02));
      body(*p, {0.03, 0.01, 0.18}, QuatFromAngleAxis(0.4, ChVector3d(0.2, -1, 0.5).GetNormalized()), g, bce);
      finish(c, *p); ++c; }
    // 15: a sphere in a cylindrical fluid
    { auto p = cyl(0.05, 2); ring(*p, 3, 0.0, 0.2, 0.15, {0.5, 0.5, 0}, CylSide::Z_NEG);
      auto g = std::make_shared<utils::ChBodyGeometry>();
      g->coll_spheres.push_back(utils::ChBodyGeometry::SphereShape({0, 0, 0}, 0.0571));
      std::vector<ChVector3d> bce;
      for (int i = 0; i < 12; i++) bce.push_back(ChVector3d(0.53 + 0.06 * std::cos(0.5 * i), 0.48 + 0.06 * std::sin(0.5 * i), 0.07 + 0.01 * (i - 6)));
      body(*p, {0.53, 0.48, 0.07}, QuatFromAngleZ(0.2), g, bce);
      finish(c, *p); ++c; }
    // 16-17: Snap2Grid and Grid2Point away from rounding ties
    {
        ChFsiProblemCartesian a(0.07);
        ChFsiProblemCylindrical b(0.07, nullptr);
        ChFsiProblemSPH* ps[2] = {&a, &b};
        for (int k = 0; k < 2; k++, ++c) {
            row(1, c, {double(k), 0.07, 3.0});
            for (int i = 0; i < 40; i++) {
                ChVector3d x(0.37 * std::sin(1.3 * i + 0.1), 0.29 * std::cos(0.7 * i + 0.2), 0.011 * i - 0.2);
                auto g = ps[k]->Snap2Grid(x);
                row(10, c, {x.x(), x.y(), x.z(), double(g.x()), double(g.y()), double(g.z())});
            }
            for (int i = 0; i < 40; i++) {
                ChVector3i g(i % 9, (i * 7) % 23 - 3, i % 5 - 2);
                auto x = ps[k]->Grid2Point(g);
                row(11, c, {double(g.x()), double(g.y()), double(g.z()), x.x(), x.y(), x.z()});
            }
        }
    }
    return 0;
}
CPP
} > "$tmp/problem.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -I"$eigen" "$tmp/problem.cpp" -o "$tmp/problem" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/problem" "$out/sph-problem.csv"
