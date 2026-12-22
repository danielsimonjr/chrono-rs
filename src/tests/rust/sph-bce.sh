#!/usr/bin/env bash
# bash sph-bce.sh BUILD OUT   (shared Chrono_core build)
# Reference BCE marker clouds of ChFsiFluidSystemSPH. The generator cuts the REAL member functions out of
# src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp with sed and compiles them unchanged, with the 64-bit Real, inside a
# stand-in class that holds only the initial spacing d0 and the number of BCE layers:
#   CreatePointsPlate, CreatePointsBoxContainer, CreatePointsBoxInterior/Exterior, CreatePointsSphereInterior/Exterior,
#   CreatePointsCylinderInterior/Exterior, CreatePointsTruncatedConeInterior/Exterior, CreatePointsCylinderAnnulus,
#   CreatePointsMesh (with its RepairDuplicateVertices pass), GetOrthogonalAxes, GetProjectedAxes, GetSegmentNormal, CreateFeaMesh1DBce, CreateFeaMesh2DBce.
# The FEA meshes are stand-ins with the members that the two FEA functions read (node positions, contact segments
# and triangles with their ownership flags, the node index map). The file itself cannot be included, because it
# includes the CUDA data manager.
# Rows (first field is the tag; c is the case number):
#   1 c, shape, spacing, layers, a, b, c, d, e, f  shape: 0 plate (x, y), 1 container (x, y, z, faces x, y, z with
#        -1 negative, 1 positive, 2 both, 0 none), 2 box interior, 3 box exterior (x, y, z), 4/5 sphere
#        interior/exterior (r, polar), 6/7 cylinder interior/exterior (r, height, polar), 8/9 truncated cone
#        interior/exterior (r, tip r, height, polar), 10 annulus (inner r, outer r, height, polar)
#   2 c, x, y, z                                    the markers of case c in generator order
#   3 c, spacing, vertex count, face count          a closed mesh for CreatePointsMesh, then
#   4 c, x, y, z (vertices)   5 c, i, j, k (faces)  6 c, x, y, z (markers)
#   7 c, spacing, layers, mode, pattern, remove center, node count, element count   an FEA mesh (8 1-D, 9 2-D:
#        mode 0 NONE, 1 AVERAGE; pattern as the enum value)
#   10 c, x, y, z (nodes)   11 c, n0, n1, own0, own1 (segments)   12 c, n0, n1, n2, own node 0-2, own edge 0-2
#   13 c, x, y, z, coord 0, coord 1, coord 2, element                                (markers with their coordinates)
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
src="$root/src/chrono_fsi/sph/ChFsiFluidSystemSPH.cpp"
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
{
cat <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <iomanip>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <vector>
#include "chrono/core/ChFrame.h"
#include "chrono/core/ChRotation.h"
#include "chrono/core/ChVector2.h"
#include "chrono/geometry/ChTriangle.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
namespace chrono { namespace fsi { namespace sph {
using Real = double;
using std::max;
using std::min;
enum class NodeDirectionsMode { NONE, AVERAGE, EXACT };
enum class BcePatternMesh1D { FULL, STAR };
enum class BcePatternMesh2D { CENTERED, OUTWARD, INWARD };
struct int2 { int x, y; };  // the CUDA vector type of the plate
struct Params { Real d0; int num_bce_layers; };
struct Node {
    ChVector3d p, v;
    const ChVector3d& GetPos() const { return p; }
    const ChVector3d& GetPosDt() const { return v; }
};
using NodePtr = std::shared_ptr<Node>;
struct Segment {
    NodePtr n[2]; bool own[2];
    NodePtr GetNode(int i) const { return n[i]; }
    bool OwnsNode(int i) const { return own[i]; }
};
struct Triangle {
    NodePtr n[3]; bool own_node[3], own_edge[3];
    NodePtr GetNode(int i) const { return n[i]; }
    bool OwnsNode(int i) const { return own_node[i]; }
    bool OwnsEdge(int i) const { return own_edge[i]; }
};
struct Surface {
    std::vector<std::shared_ptr<Segment>> segs;
    std::vector<std::shared_ptr<Triangle>> tris;
    const std::vector<std::shared_ptr<Segment>>& GetSegmentsXYZ() const { return segs; }
    const std::vector<std::shared_ptr<Triangle>>& GetTrianglesXYZ() const { return tris; }
};
struct FsiMesh {
    int index = 0;
    std::shared_ptr<Surface> contact_surface;
    std::map<NodePtr, int> ptr2ind_map;
    std::vector<NodePtr> nodes;
    size_t GetNumNodes() const { return nodes.size(); }
};
using FsiMesh1D = FsiMesh;
using FsiMesh2D = FsiMesh;
class ChFsiFluidSystemSPH {
  public:
    std::unique_ptr<Params> m_paramsH = std::make_unique<Params>();
    NodeDirectionsMode m_node_directions_mode = NodeDirectionsMode::NONE;
    int m_num_flex1D_elements = 0, m_num_flex2D_elements = 0;
    std::vector<ChVector3d> CreatePointsPlate(const ChVector2d& size) const;
    std::vector<ChVector3d> CreatePointsBoxContainer(const ChVector3d& size, const ChVector3i& faces) const;
    std::vector<ChVector3d> CreatePointsBoxInterior(const ChVector3d& size) const;
    std::vector<ChVector3d> CreatePointsBoxExterior(const ChVector3d& size) const;
    std::vector<ChVector3d> CreatePointsSphereInterior(double radius, bool polar) const;
    std::vector<ChVector3d> CreatePointsSphereExterior(double radius, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderInterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderExterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsConeInterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsTruncatedConeInterior(double rad, double rad_tip, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsConeExterior(double rad, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsTruncatedConeExterior(double rad, double rad_tip, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsCylinderAnnulus(double rad_inner, double rad_outer, double height, bool polar) const;
    std::vector<ChVector3d> CreatePointsMesh(ChTriangleMeshConnected& mesh) const;
    void CreateFeaMesh1DBce(std::shared_ptr<FsiMesh1D> fsi_mesh, BcePatternMesh1D pattern, bool remove_center,
                            std::vector<ChVector3i>& bce_ids, std::vector<ChVector3d>& bce_coords, std::vector<ChVector3d>& bce);
    void CreateFeaMesh2DBce(std::shared_ptr<FsiMesh2D> fsi_mesh, BcePatternMesh2D pattern, bool remove_center,
                            std::vector<ChVector3i>& bce_ids, std::vector<ChVector3d>& bce_coords, std::vector<ChVector3d>& bce);
};
CPP
sed -n '/^void GetOrthogonalAxes(/,/^void ChFsiFluidSystemSPH::AddRigidBodyBce(/p' "$src" | sed '$d' | grep -v '^#endif'
sed -n '/^const Real pi = /,/^double ChFsiFluidSystemSPH::GetKernelLength(/p' "$src" | sed '$d'
cat <<'CPP'
}}}
using namespace chrono;
using namespace chrono::fsi::sph;
static std::ofstream csv;
static void row(int tag, std::initializer_list<double> v) {
    csv << tag;
    for (double x : v) csv << ',' << x;
    csv << '\n';
}
static void points(int tag, int c, const std::vector<ChVector3d>& p) {
    for (const auto& v : p) row(tag, {double(c), v.x(), v.y(), v.z()});
}
int main(int, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    ChFsiFluidSystemSPH sys;
    int c = 0;
    auto shape = [&](int kind, double spacing, int layers, std::initializer_list<double> a) {
        sys.m_paramsH->d0 = spacing;
        sys.m_paramsH->num_bce_layers = layers;
        std::vector<double> v(a);
        v.resize(6, 0.0);
        row(1, {double(c), double(kind), spacing, double(layers), v[0], v[1], v[2], v[3], v[4], v[5]});
        std::vector<ChVector3d> p;
        switch (kind) {
            case 0: p = sys.CreatePointsPlate({v[0], v[1]}); break;
            case 1: p = sys.CreatePointsBoxContainer({v[0], v[1], v[2]}, ChVector3i(int(v[3]), int(v[4]), int(v[5]))); break;
            case 2: p = sys.CreatePointsBoxInterior({v[0], v[1], v[2]}); break;
            case 3: p = sys.CreatePointsBoxExterior({v[0], v[1], v[2]}); break;
            case 4: p = sys.CreatePointsSphereInterior(v[0], v[1] != 0); break;
            case 5: p = sys.CreatePointsSphereExterior(v[0], v[1] != 0); break;
            case 6: p = sys.CreatePointsCylinderInterior(v[0], v[1], v[2] != 0); break;
            case 7: p = sys.CreatePointsCylinderExterior(v[0], v[1], v[2] != 0); break;
            case 8: p = v[1] == 0 ? sys.CreatePointsConeInterior(v[0], v[2], v[3] != 0) : sys.CreatePointsTruncatedConeInterior(v[0], v[1], v[2], v[3] != 0); break;
            case 9: p = v[1] == 0 ? sys.CreatePointsConeExterior(v[0], v[2], v[3] != 0) : sys.CreatePointsTruncatedConeExterior(v[0], v[1], v[2], v[3] != 0); break;
            case 10: p = sys.CreatePointsCylinderAnnulus(v[0], v[1], v[2], v[3] != 0); break;
        }
        points(2, c, p);
        ++c;
    };
    shape(0, 0.1, 3, {1.0, 0.6});
    shape(0, 0.1, 1, {0.25, 0.33});
    shape(0, 0.07, 2, {0.5, 0.21});
    shape(1, 0.1, 3, {0.5, 0.4, 0.3, 2, 2, -1});
    shape(1, 0.1, 2, {0.7, 0.45, 0.5, 1, -1, 2});
    shape(1, 0.12, 1, {0.5, 0.5, 0.5, 0, 0, 1});
    shape(1, 0.1, 2, {0.4, 0.3, 0.2, -1, 1, 0});
    for (int L : {1, 3}) {
        shape(2, 0.1, L, {0.7, 0.6, 0.6});  // 7 points or more per axis: layered for L = 3
        shape(3, 0.1, L, {0.5, 0.4, 0.3});
    }
    shape(2, 0.1, 2, {1.0, 0.3, 0.6});
    shape(2, 0.1, 2, {0.25, 0.65, 0.45});
    shape(3, 0.1, 2, {0.33, 0.27, 0.5});
    for (double polar : {1.0, 0.0}) {
        shape(4, 0.1, 3, {0.5, polar});
        shape(4, 0.1, 2, {0.37, polar});
        shape(4, 0.1, 3, {0.15, polar});
        shape(4, 0.1, 1, {0.3, polar});
        shape(4, 0.1, 1, {0.457, polar});  // 5 (0.457 / 5) rounds above the radius
        shape(5, 0.1, 3, {0.3, polar});
        shape(5, 0.1, 2, {0.37, polar});
        shape(5, 0.1, 1, {0.25, polar});
        shape(5, 0.1, 1, {0.48, polar});  // the pole level of the inflated sphere rounds above its radius
        shape(6, 0.1, 3, {0.4, 0.7, polar});
        shape(6, 0.1, 3, {0.2, 1.0, polar});
        shape(6, 0.1, 2, {0.43, 0.27, polar});
        shape(6, 0.1, 1, {0.35, 0.5, polar});
        shape(7, 0.1, 3, {0.3, 0.6, polar});
        shape(7, 0.1, 2, {0.33, 0.55, polar});
        shape(7, 0.1, 1, {0.25, 0.3, polar});
        shape(8, 0.1, 3, {0.5, 0.0, 0.8, polar});
        shape(8, 0.1, 2, {0.5, 0.2, 0.8, polar});
        shape(8, 0.1, 1, {0.33, 0.1, 0.45, polar});
        shape(8, 0.1, 1, {0.2, 0.0, 0.8, polar});
        shape(9, 0.1, 3, {0.4, 0.0, 0.6, polar});
        shape(9, 0.1, 2, {0.5, 0.2, 0.8, polar});
        shape(9, 0.1, 1, {0.33, 0.1, 0.45, polar});
        shape(10, 0.1, 1, {0.3, 0.5, 0.6, polar});
        shape(10, 0.1, 1, {0.25, 0.42, 0.37, polar});
    }
    // Closed meshes for CreatePointsMesh: a tilted box and an octahedron, both built by hand without shared
    // vertex duplicates.
    auto mesh = [&](double spacing, std::vector<ChVector3d> v, std::vector<ChVector3i> f) {
        sys.m_paramsH->d0 = spacing;
        ChTriangleMeshConnected m;
        m.m_vertices = v;
        m.m_face_v_indices = f;
        row(3, {double(c), spacing, double(v.size()), double(f.size())});
        for (const auto& p : v) row(4, {double(c), p.x(), p.y(), p.z()});
        for (const auto& t : f) row(5, {double(c), double(t.x()), double(t.y()), double(t.z())});
        points(6, c, sys.CreatePointsMesh(m));
        ++c;
    };
    {
        ChFramed X(ChVector3d(0.1, -0.05, 0.2), QuatFromAngleAxis(0.3, ChVector3d(1, 2, 3).GetNormalized()));
        std::vector<ChVector3d> v;
        for (int i = 0; i < 8; ++i) v.push_back(X * ChVector3d(i & 1 ? 0.35 : -0.35, i & 2 ? 0.25 : -0.25, i & 4 ? 0.3 : -0.3));
        std::vector<ChVector3i> f = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                                     {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
        mesh(0.1, v, f);
    }
    mesh(0.07, {{0.4, 0, 0}, {-0.4, 0, 0}, {0, 0.3, 0}, {0, -0.3, 0}, {0, 0, 0.35}, {0, 0, -0.35}},
         {{0, 2, 4}, {2, 1, 4}, {1, 3, 4}, {3, 0, 4}, {2, 0, 5}, {1, 2, 5}, {3, 1, 5}, {0, 3, 5}});
    // RepairDuplicateVertices(1e-9): vertex 2 lies within 1e-9 of vertex 0, which comes first and replaces it, so the
    // bounding box and the grid start 5e-10 off the corner.
    mesh(0.07, {{-0.4 + 5e-10, 4e-10, -3e-10}, {0.4, 0, 0}, {-0.4, 0, 0}, {0, 0.3, 0}, {0, -0.3, 0}, {0, 0, 0.35}, {0, 0, -0.35}},
         {{1, 3, 5}, {3, 2, 5}, {2, 4, 5}, {4, 1, 5}, {3, 1, 6}, {2, 3, 6}, {4, 2, 6}, {1, 4, 6}});
    // FEA meshes. Nodes are shared by pointer, as in a contact surface.
    auto nodes = [&](FsiMesh& m, std::vector<ChVector3d> p) {
        for (size_t i = 0; i < p.size(); ++i) {
            auto n = std::make_shared<Node>();
            n->p = p[i];
            n->v = ChVector3d(0.1 * i, -0.2, 0.05);
            m.ptr2ind_map[n] = int(i);
            m.nodes.push_back(n);
            row(10, {double(c), p[i].x(), p[i].y(), p[i].z()});
        }
    };
    auto markers = [&](const std::vector<ChVector3i>& ids, const std::vector<ChVector3d>& coords, const std::vector<ChVector3d>& p) {
        for (size_t i = 0; i < p.size(); ++i)
            row(13, {double(c), p[i].x(), p[i].y(), p[i].z(), coords[i].x(), coords[i].y(), coords[i].z(), double(ids[i].y())});
    };
    const std::vector<ChVector3d> cable = {{0, 0, 0}, {0.3, 0.05, 0.02}, {0.55, 0.3, 0.1}, {0.6, 0.62, 0.4}, {0.6, 0.95, 0.4}};
    const bool own1[4][2] = {{true, true}, {false, true}, {false, true}, {false, false}};
    for (int mode : {0, 1})
        for (auto pattern : {BcePatternMesh1D::FULL, BcePatternMesh1D::STAR})
            for (int L : {1, 2, 3})
                for (bool rc : {false, true}) {
                    if (L == 1 && (rc || pattern == BcePatternMesh1D::STAR)) continue;
                    double spacing = L == 2 ? 0.07 : 0.1;
                    sys.m_paramsH->d0 = spacing;
                    sys.m_paramsH->num_bce_layers = L;
                    sys.m_node_directions_mode = mode ? NodeDirectionsMode::AVERAGE : NodeDirectionsMode::NONE;
                    auto m = std::make_shared<FsiMesh>();
                    m->contact_surface = std::make_shared<Surface>();
                    row(8, {double(c), spacing, double(L), double(mode), double(int(pattern)), double(rc), double(cable.size()), 4.0});
                    nodes(*m, cable);
                    for (int s = 0; s < 4; ++s) {
                        auto seg = std::make_shared<Segment>();
                        seg->n[0] = m->nodes[s];
                        seg->n[1] = m->nodes[s + 1];
                        seg->own[0] = own1[s][0];
                        seg->own[1] = own1[s][1];
                        m->contact_surface->segs.push_back(seg);
                        row(11, {double(c), double(s), double(s + 1), double(own1[s][0]), double(own1[s][1])});
                    }
                    std::vector<ChVector3i> ids;
                    std::vector<ChVector3d> coords, p;
                    sys.CreateFeaMesh1DBce(m, pattern, rc, ids, coords, p);
                    markers(ids, coords, p);
                    ++c;
                }
    // A vertical cable exercises the x-axis fallback of GetOrthogonalAxes.
    {
        sys.m_paramsH->d0 = 0.1;
        sys.m_paramsH->num_bce_layers = 2;
        sys.m_node_directions_mode = NodeDirectionsMode::AVERAGE;
        auto m = std::make_shared<FsiMesh>();
        m->contact_surface = std::make_shared<Surface>();
        std::vector<ChVector3d> p0 = {{0, 0, 0}, {0.01, 0.35, 0}, {0.0, 0.6, 0.3}};
        row(8, {double(c), 0.1, 2.0, 1.0, 0.0, 0.0, 3.0, 2.0});
        nodes(*m, p0);
        for (int s = 0; s < 2; ++s) {
            auto seg = std::make_shared<Segment>();
            seg->n[0] = m->nodes[s];
            seg->n[1] = m->nodes[s + 1];
            seg->own[0] = s == 0;
            seg->own[1] = true;
            m->contact_surface->segs.push_back(seg);
            row(11, {double(c), double(s), double(s + 1), double(s == 0), 1.0});
        }
        std::vector<ChVector3i> ids;
        std::vector<ChVector3d> coords, p;
        sys.CreateFeaMesh1DBce(m, BcePatternMesh1D::FULL, false, ids, coords, p);
        markers(ids, coords, p);
        ++c;
    }
    // Shells: four triangles of a folded quad strip with mixed ownership.
    const std::vector<ChVector3d> shell = {{0, 0, 0}, {0.4, 0, 0.02}, {0, 0.3, 0}, {0.42, 0.33, 0.05}, {0.8, 0.05, 0.2}, {0.75, 0.4, 0.3}};
    const int tri[4][3] = {{0, 1, 2}, {1, 3, 2}, {1, 4, 3}, {4, 5, 3}};
    const bool ownn[4][3] = {{true, true, true}, {false, true, false}, {false, true, false}, {false, true, false}};
    const bool owne[4][3] = {{true, true, true}, {false, true, true}, {true, true, false}, {true, true, false}};
    for (int mode : {0, 1})
        for (auto pattern : {BcePatternMesh2D::CENTERED, BcePatternMesh2D::OUTWARD, BcePatternMesh2D::INWARD})
            for (int L : {1, 2, 3})
                for (bool rc : {false, true}) {
                    if (mode == 1 && L != 2) continue;
                    double spacing = L == 2 ? 0.07 : 0.1;
                    sys.m_paramsH->d0 = spacing;
                    sys.m_paramsH->num_bce_layers = L;
                    sys.m_node_directions_mode = mode ? NodeDirectionsMode::AVERAGE : NodeDirectionsMode::NONE;
                    auto m = std::make_shared<FsiMesh>();
                    m->contact_surface = std::make_shared<Surface>();
                    row(9, {double(c), spacing, double(L), double(mode), double(int(pattern)), double(rc), double(shell.size()), 4.0});
                    nodes(*m, shell);
                    for (int t = 0; t < 4; ++t) {
                        auto tr = std::make_shared<Triangle>();
                        for (int k = 0; k < 3; ++k) {
                            tr->n[k] = m->nodes[tri[t][k]];
                            tr->own_node[k] = ownn[t][k];
                            tr->own_edge[k] = owne[t][k];
                        }
                        m->contact_surface->tris.push_back(tr);
                        row(12, {double(c), double(tri[t][0]), double(tri[t][1]), double(tri[t][2]), double(ownn[t][0]), double(ownn[t][1]), double(ownn[t][2]),
                                 double(owne[t][0]), double(owne[t][1]), double(owne[t][2])});
                    }
                    std::vector<ChVector3i> ids;
                    std::vector<ChVector3d> coords, p;
                    sys.CreateFeaMesh2DBce(m, pattern, rc, ids, coords, p);
                    markers(ids, coords, p);
                    ++c;
                }
    return 0;
}
CPP
} > "$tmp/bce.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$build" -I"$eigen" "$tmp/bce.cpp" -o "$tmp/bce" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/bce" "$out/sph-bce.csv"
