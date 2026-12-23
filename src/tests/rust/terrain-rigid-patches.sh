#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-rigid-patches.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-rigid-patches.csv from RigidTerrain.cpp: patch records,
# ground bodies, RemovePatch and BindPatch, the ChTerrain functors, the
# point-cloud patch and the mesh exports. The first column is the row kind:
# 1 patch: scene, index, PatchType, name number (patch_N), float friction,
#   visualize, diffuse rgb, texture flag, texture scale x y, body position
#   xyz, body rotation wxyz, fixed, collision family, family mask (16 bits),
#   shape count, m_radius.
# 2 shape: scene, patch, shape, shape position xyz, box lengths xyz (zeros
#   for a mesh shape).
# 3 query: scene, k, location xyz, FindPoint hit, GetProperties height,
#   point xyz, normal xyz, friction (the FindPoint flag, then GetProperties;
#   the generator checks that the single getters agree with it).
# 4 mesh: scene, vertex count, face count, m_radius; 5 vertex: scene, k, xyz;
#   6 face: scene, k, three vertex indices.
# 7 export: scene, kind (0 Wavefront, 1 POV-Ray flat, 2 POV-Ray smoothed),
#   file count, total bytes, FNV-1a 48-bit hash of the files in patch order.
# 8 levels of slope.bmp: scene, width, height, then the STB gray levels.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-rigid-patches.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
sed 's@chrono_vehicle/utils/ChVehicleUtilsJSON.h@chrono/input_output/ChUtilsJSON.h@' \
    "$root/src/chrono_vehicle/terrain/RigidTerrain.cpp" > "$tmp/RigidTerrain.cpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/core/ChRotation.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/assets/ChVisualSystem.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChTexture.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/input_output/ChUtilsInputOutput.h"
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_thirdparty/stb/stb.h"
// The patch fields and the private patch types are read directly.
#define private public
#define protected public
#include "RigidTerrain.cpp"
#undef private
#undef protected
#include "chrono_thirdparty/stb/stb_image.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;

std::shared_ptr<ChContactMaterialNSC> Material(float mu) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(mu);
    return m;
}

void Patches(int scene, const RigidTerrain& t) {
    int i = 0;
    for (auto& p : t.GetPatches()) {
        auto b = p->GetGroundBody();
        auto m = b->GetCollisionModel();
        auto c = p->m_vis_mat->GetDiffuseColor();
        bool tex = !p->m_vis_mat->GetKdTexture().empty();
        auto sc = p->m_vis_mat->GetTextureScale();
        int number = std::stoi(b->GetName().substr(6));
        out << 1 << ',' << scene << ',' << i << ',' << int(p->m_type) << ',' << number << ',' << double(p->m_friction)
            << ',' << p->m_visualize << ',' << c.R << ',' << c.G << ',' << c.B << ',' << tex << ',' << sc.x() << ','
            << sc.y() << ',' << b->GetPos().x() << ',' << b->GetPos().y() << ',' << b->GetPos().z() << ','
            << b->GetRot().e0() << ',' << b->GetRot().e1() << ',' << b->GetRot().e2() << ',' << b->GetRot().e3()
            << ',' << b->IsFixed() << ',' << m->GetFamily() << ',' << (unsigned short)m->GetFamilyMask() << ','
            << m->GetNumShapes() << ',' << p->m_radius << '\n';
        int k = 0;
        for (auto& s : m->GetShapeInstances()) {
            ChVector3d len(0, 0, 0);
            if (auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(s.shape))
                len = box->GetLengths();
            auto pos = s.frame.GetPos();
            out << 2 << ',' << scene << ',' << i << ',' << k++ << ',' << pos.x() << ',' << pos.y() << ',' << pos.z()
                << ',' << len.x() << ',' << len.y() << ',' << len.z() << '\n';
        }
        i++;
    }
}

// GetProperties and the single getters, which must agree with it.
void Query(int scene, int& k, const RigidTerrain& t, ChVector3d loc) {
    ChVector3d p, n, fp, fn;
    double h, fh;
    float mu, fmu;
    bool hit = t.FindPoint(loc, fp, fh, fn, fmu);
    t.GetProperties(loc, p, h, n, mu);
    if (t.GetHeight(loc) != h || !(t.GetNormal(loc) == n) || !(t.GetPoint(loc) == p) ||
        t.GetCoefficientFriction(loc) != mu)
        throw std::runtime_error("inconsistent terrain queries");
    out << 3 << ',' << scene << ',' << k++ << ',' << loc.x() << ',' << loc.y() << ',' << loc.z() << ',' << hit << ','
        << h << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << n.x() << ',' << n.y() << ',' << n.z() << ','
        << double(mu) << '\n';
}

void Mesh(int scene, const RigidTerrain::MeshPatch& p) {
    auto& v = p.m_trimesh->GetCoordsVertices();
    auto& f = p.m_trimesh->GetIndicesVertices();
    out << 4 << ',' << scene << ',' << v.size() << ',' << f.size() << ',' << p.m_radius << '\n';
    for (size_t k = 0; k < v.size(); k++)
        out << 5 << ',' << scene << ',' << k << ',' << v[k].x() << ',' << v[k].y() << ',' << v[k].z() << '\n';
    for (size_t k = 0; k < f.size(); k++)
        out << 6 << ',' << scene << ',' << k << ',' << f[k].x() << ',' << f[k].y() << ',' << f[k].z() << '\n';
}

void Export(int scene, int kind, const std::vector<std::string>& files) {
    uint64_t hash = 0xcbf29ce484222325ull;
    size_t bytes = 0;
    for (auto& name : files) {
        std::ifstream in(name, std::ios::binary);
        std::stringstream ss;
        ss << in.rdbuf();
        for (unsigned char c : ss.str()) {
            hash ^= c;
            hash *= 0x100000001b3ull;
        }
        bytes += ss.str().size();
    }
    out << 7 << ',' << scene << ',' << kind << ',' << files.size() << ',' << bytes << ','
        << (hash & ((1ull << 48) - 1)) << '\n';
}

std::vector<ChVector3d> Cloud() {
    std::vector<ChVector3d> cloud;
    for (int i = 0; i <= 40; i++)
        for (int j = 0; j <= 32; j++) {
            double x = -5.2 + i * 0.26, y = -4.2 + j * 0.2625;
            double z = 0.4 * std::sin(0.9 * x) * std::cos(0.6 * y) + (x > 1 ? 0.5 : 0) + 0.002 * ((i * 7 + j * 3) % 5);
            cloud.push_back(ChVector3d(x, y, z));
        }
    return cloud;
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    const std::string dir = argv[3];
    out.open(argv[2]);
    out << std::setprecision(17);
    const std::string obj = GetVehicleDataFile("terrain/meshes/halfround_100mm.obj");
    const std::string bmp = GetVehicleDataFile("terrain/height_maps/slope.bmp");
    {
        STB img;
        if (!img.ReadFromFile(bmp, 1))
            throw std::runtime_error("cannot read the height map");
        out << 8 << ',' << 10 << ',' << img.GetWidth() << ',' << img.GetHeight();
        for (int iy = 0; iy < img.GetHeight(); iy++)
            for (int ix = 0; ix < img.GetWidth(); ix++)
                out << ',' << img.Gray(ix, iy);
        out << '\n';
    }
    {
        // Scene 10: one patch of each kind; scene 11 after RemovePatch and BindPatch.
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        auto a = t.AddPatch(Material(0.9f), ChCoordsys<>(ChVector3d(1, 2, 0.3), QuatFromAngleZ(0.4)), 6, 4, 0.5);
        auto b = t.AddPatch(Material(0.55f), ChCoordsys<>(ChVector3d(-5, 0, 0), QUNIT), 7, 3.2, 2, true, 1.5);
        t.AddPatch(Material(0.6f), ChCoordsys<>(ChVector3d(3, -2, 0.25), QuatFromAngleZ(0.4)), obj, true, 0.01);
        t.AddPatch(Material(0.7f), ChCoordsys<>(ChVector3d(0, 6, 0.1), QuatFromAngleX(0.1)), bmp, 4, 2, -0.2, 0.3,
                   false, 0, false);
        a->SetColor(ChColor(0.2f, 0.4f, 0.6f));
        b->SetTexture(bmp, 2, 3);
        t.SetCollisionFamily(5);
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        Patches(10, t);
        int k = 0;
        for (double x = -9; x <= 6; x += 0.9)
            for (double y : {-2.5, -0.4, 1.3, 2.6, 6.0, 6.4})
                Query(10, k, t, ChVector3d(x, y, 3));
        std::vector<std::string> objs, incs;
        t.ExportMeshWavefront(dir);
        t.ExportMeshPovray(dir, false);
        Export(10, 0, {dir + "/halfround_100mm.obj", dir + "/slope.obj"});
        Export(10, 1, {dir + "/halfround_100mm.inc", dir + "/slope.inc"});
        t.ExportMeshPovray(dir, true);
        Export(10, 2, {dir + "/halfround_100mm.inc", dir + "/slope.inc"});
        t.RemovePatch(b);
        auto c = t.AddPatch(Material(0.4f), ChCoordsys<>(ChVector3d(4, 4, -0.2), QUNIT), 2, 2, 0.3, true, 0.7);
        t.BindPatch(c);
        sys.DoStepDynamics(1e-3);
        Patches(11, t);
        k = 0;
        for (double x = -9; x <= 6; x += 1.5)
            Query(11, k, t, ChVector3d(x, 4.5, 3));
    }
    {
        // Scene 12: BindPatch before Initialize does nothing; Initialize
        // without patches leaves the terrain uninitialized.
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        t.Initialize();
        auto p = t.AddPatch(Material(0.8f), ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 2, 2);
        t.BindPatch(p);
        Patches(12, t);
        t.Initialize();
        Patches(13, t);
    }
    {
        // Scene 14: the height functor alone; scene 15: all four functors.
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        t.AddPatch(Material(0.5f), ChCoordsys<>(ChVector3d(0, 0, 0.2), QuatFromAngleY(0.1)), 4, 4);
        t.Initialize();
        class H : public ChTerrain::HeightFunctor {
            double operator()(const ChVector3d& l) override { return 0.1 * l.x() - 0.2 * l.y(); }
        };
        class P : public ChTerrain::PointFunctor {
            ChVector3d operator()(const ChVector3d& l) override { return ChVector3d(l.x(), l.y(), 0.3 * l.x()); }
        };
        class N : public ChTerrain::NormalFunctor {
            ChVector3d operator()(const ChVector3d& l) override { return ChVector3d(-0.1, 0.2, 1).GetNormalized(); }
        };
        class F : public ChTerrain::FrictionFunctor {
            float operator()(const ChVector3d& l) override { return float(0.3 + 0.01 * l.x()); }
        };
        t.RegisterHeightFunctor(chrono_types::make_shared<H>());
        int k = 0;
        for (double x : {-3.0, 0.0, 1.7, 5.0})
            Query(14, k, t, ChVector3d(x, 0.5, 2));
        t.RegisterPointFunctor(chrono_types::make_shared<P>());
        t.RegisterNormalFunctor(chrono_types::make_shared<N>());
        t.RegisterFrictionFunctor(chrono_types::make_shared<F>());
        k = 0;
        for (double x : {-3.0, 0.0, 1.7, 5.0})
            Query(15, k, t, ChVector3d(x, 0.5, 2));
    }
    {
        // Scenes 16 and 17: point-cloud patches, refined and smoothed, then coarse.
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        auto cloud = Cloud();
        auto p = t.AddPatch(Material(0.65f), ChCoordsys<>(ChVector3d(0.5, -0.3, 0.1), QuatFromAngleZ(0.2)), cloud, 10, 8,
                            8, 20, 3, 10, 0.25, 0.4, 0.001);
        auto q = t.AddPatch(Material(0.35f), ChCoordsys<>(ChVector3d(30, 0, 0), QUNIT), cloud, 10, 8, 30, 20, 0, 30, 0,
                            1, 0.0);
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        Mesh(16, *std::static_pointer_cast<RigidTerrain::MeshPatch>(p));
        Mesh(17, *std::static_pointer_cast<RigidTerrain::MeshPatch>(q));
        int k = 0;
        for (double x = -4.5; x <= 4.6; x += 0.7)
            for (double y = -3.6; y <= 3.7; y += 0.9)
                Query(16, k, t, ChVector3d(x + 0.5, y - 0.3, 3));
        k = 0;
        for (double x = -4.5; x <= 4.6; x += 1.1)
            for (double y = -3.6; y <= 3.7; y += 1.3)
                Query(17, k, t, ChVector3d(x + 30, y, 3));
    }
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/export"
"$tmp/reference" "$root" "$out/terrain-rigid-patches.csv" "$tmp/export" > /dev/null
