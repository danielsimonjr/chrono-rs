#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-scm.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-scm.csv from the real SCMTerrain (SCMTerrain.cpp) on a flat
# patch, with the double-precision reference ray cast of the active domains
# (EnableRaycastGpuReference) against triangle-mesh bodies. Every body state is
# imposed before each DoStepDynamics: rotation first, then velocities.
# The node records use double storage (CH_USE_SCM_DOUBLE=ON), as the Rust grid
# does; the default float storage rounds every stored level and stress.
# Rows start with a kind:
#   0, scene, step, body, force xyz, torque xyz (GetContactForceBody, world)
#   1, scene, step, ray hits, contact patches, modified nodes
#   2, scene, step, i, j, level, sinkage, plastic sinkage, elastic sinkage,
#      sigma, yield sigma, kshear, tau (every node of GetModifiedNodes)
#   3, scene, i, j, level, plastic sinkage, yield sigma, kshear (every
#      recorded node after the last step)
#   4, scene, step, i, j, level (scenes 4 and 6: every modified node without load)
#   5, scene, step, erosion nodes (scenes 4 and 6)
#   6, scene, step, GetNumRayCasts, GetNumDeformedNodes (scenes 0 to 7)
#   7, scene, vertex, xyz, normal xyz, rgb, uv (scene 7: every vertex of
#      the visualization mesh after the last step)
#   8, scene, WriteMesh bytes, FNV-1a 48-bit hash of the file (scene 7)
#   9, scene, GetTestHeight, GetColormapType, GetCoefficientFriction at
#      (0.5, 0.25, 0) without and with a friction functor (scene 7)
#  10, scene, step, GetNumRayCasts, recorded nodes outside the boundary
#      (scene 8)
# In scenes 4 and 6 the rows of kinds 1 and 2 hold only the nodes with sigma > 0.
# Scene 0: a 20-sided wheel pressed, unloaded, lifted clear and pressed again.
# Scene 1: a box with SCMContactableData and the wheel on a softer soil with
#          Kc, n < 1 and damping: two patches.
# Scene 2: the wheel on a patch placed by SetReferenceFrame (tilted, shifted).
# Scene 3: two overlapping active domains that spin with the wheel and a
#          yawed box ahead of it with a narrow domain, whose slab test
#          rejects the corners of its projected range, and a domain below the
#          ray origins, which rejects every node: only the box nodes inside
#          the wheel domains or the narrow domain are cast.
# Scene 4: bulldozing without erosion iterations under a yawing box that
#          sinks while it slides: raised patch boundaries, the raised
#          reference of nodes pressed later and the erosion domain count.
# Scene 5: a box slides while it sinks, then stops and is pressed straight
#          down: with no tangential speed the C++ normalizes a zero tangent
#          to world +X and keeps pushing along +X (compiled quirk).
# Scene 6: scene 4 with three erosion iterations. SCMLoader smooths in place
#          while it iterates an unordered_set, so its result depends on the
#          bucket order of the standard library: one rehash of that set moves
#          a raised node by 2.2 mm. The compiled copy of SCMTerrain.cpp below
#          differs only in that loop, which visits the same nodes sorted by
#          row, then column, in scene 6 and in the set order otherwise. Rows
#          of kinds 2 and 4 are written every tenth step.
# Scene 7: scene 0 with a visualization mesh, a 6 cm test height and a
#          boundary that the reference ray cast ignores (compiled quirk). The
#          plot type cycles through all fourteen values, one per step, over
#          -0.01 to 0.06 with the viridis map, then inferno from step 25.
#          Before step 30 SetModifiedNodes sets four entries (one node twice);
#          from step 45 the terrain runs in co-simulation mode.
# Scene 8: scene 0 through the Bullet ray cast with a boundary box: only the
#          ray counts are compared (Bullet rays are single precision).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-scm.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The configuration header of the vehicle module, with double node storage
# and without the optional OpenCRG, CRM and GPU back-ends.
mkdir -p "$tmp/chrono_vehicle"
sed -e 's/@CHRONO_SCM_USE_DOUBLE@/#define CHRONO_SCM_USE_DOUBLE/' -e 's/^@\(CHRONO_[A-Z_]*\)@$/#undef \1/' \
    "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
# SCMTerrain.cpp with the erosion sweep routed through ErosionSweep (scene 6).
mkdir -p "$tmp/chrono_vehicle/terrain"
sweep='            for (const auto& ij : erosion_domain) {'
[ "$(grep -cxF -- "$sweep" "$root/src/chrono_vehicle/terrain/SCMTerrain.cpp")" = 1 ] || {
    echo "terrain-scm.sh: the erosion sweep of SCMTerrain.cpp changed" >&2
    exit 1
}
awk -v sweep="$sweep" '$0 == sweep { print "            for (const auto& ij : ErosionSweep(erosion_domain)) {"; next } { print }' \
    "$root/src/chrono_vehicle/terrain/SCMTerrain.cpp" > "$tmp/chrono_vehicle/terrain/SCMTerrain.cpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iterator>
#include <string>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"

// The erosion sweep of scene 6 visits the nodes by row, then column.
bool sorted_sweep = false;
template <class Set>
std::vector<chrono::ChVector2i> ErosionSweep(const Set& nodes) {
    std::vector<chrono::ChVector2i> order(nodes.begin(), nodes.end());
    if (sorted_sweep)
        std::sort(order.begin(), order.end(), [](const chrono::ChVector2i& a, const chrono::ChVector2i& b) {
            return a.y() != b.y() ? a.y() < b.y() : a.x() < b.x();
        });
    return order;
}

#include "chrono_vehicle/terrain/SCMTerrain.cpp"
#include "chrono_vehicle/terrain/SCMTerrainGpu.cpp"
#include "chrono_vehicle/terrain/SCMTerrainRaycastGpu.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;
const double kDelta = 0.0625;
const double kDt = 0.01;
const float kEnvelope = 0.0078125f;

// Prism of n sides around the body Y axis, radius r, half width w.
std::shared_ptr<ChTriangleMeshConnected> Wheel(double r, double w, int n) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& v = m->GetCoordsVertices();
    auto& f = m->GetIndicesVertices();
    for (int k = 0; k < n; k++) {
        double a = CH_2PI * (k + 0.5) / n;
        v.push_back(ChVector3d(r * std::cos(a), -w, r * std::sin(a)));
        v.push_back(ChVector3d(r * std::cos(a), +w, r * std::sin(a)));
    }
    for (int k = 0; k < n; k++) {
        int a = 2 * k, b = 2 * ((k + 1) % n);
        f.push_back(ChVector3i(a, b, a + 1));
        f.push_back(ChVector3i(b, b + 1, a + 1));
    }
    for (int k = 1; k + 1 < n; k++) {
        f.push_back(ChVector3i(0, 2 * (k + 1), 2 * k));
        f.push_back(ChVector3i(1, 2 * k + 1, 2 * (k + 1) + 1));
    }
    return m;
}

std::shared_ptr<ChTriangleMeshConnected> Box(ChVector3d h) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& v = m->GetCoordsVertices();
    for (int k = 0; k < 8; k++)
        v.push_back(ChVector3d((k & 1 ? 1 : -1) * h.x(), (k & 2 ? 1 : -1) * h.y(), (k & 4 ? 1 : -1) * h.z()));
    int faces[12][3] = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                        {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
    for (auto& t : faces)
        m->GetIndicesVertices().push_back(ChVector3i(t[0], t[1], t[2]));
    return m;
}

std::shared_ptr<ChBody> Add(ChSystem& sys, std::shared_ptr<ChTriangleMeshConnected> mesh) {
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(1000);
    body->SetInertiaXX(ChVector3d(100, 100, 100));
    auto model = chrono_types::make_shared<ChCollisionModel>();
    model->SetEnvelope(kEnvelope);
    auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
    model->AddShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(mat, mesh, false, false, 0.0), ChFrame<>());
    body->AddCollisionModel(model);
    body->EnableCollision(true);
    sys.AddBody(body);
    return body;
}

struct Pose {
    ChVector3d pos, vel, angvel;
    ChQuaterniond rot;
};

// Wheel path in the SCM frame: rolling with slip, pressed, unloaded,
// lifted clear (bottom above the 10 cm ray window) and pressed again.
Pose WheelPose(int k, double x0, double y0) {
    double t = k * kDt;
    double depth, rate;
    if (k < 20) {
        depth = 0.002 * k, rate = 0.2;
    } else if (k < 30) {
        depth = 0.04 - 0.003 * (k - 20), rate = -0.3;
    } else if (k < 36) {
        depth = -0.2, rate = 0;
    } else {
        depth = 0.004 * (k - 36), rate = 0.4;
    }
    Pose p;
    p.pos = ChVector3d(x0 + 0.5 * t, y0 + 0.03 * t, 0.3 - depth);
    p.vel = ChVector3d(0.5, 0.03, -rate);
    double spin = 1.2 * t;
    p.rot = QuatFromAngleX(0.05 + 0.1 * t) * QuatFromAngleY(spin);
    p.angvel = ChVector3d(0.1, 1.2, 0.02);
    return p;
}

Pose BoxPose(int k) {
    double t = k * kDt;
    double depth = k < 25 ? 0.0015 * k : 0.0375 - 0.0005 * (k - 25);
    Pose p;
    p.pos = ChVector3d(-0.5 + 0.3 * t, 0.2 - 0.2 * t, 0.05 - depth);
    p.vel = ChVector3d(0.3, -0.2, k < 25 ? -0.15 : 0.05);
    p.rot = QuatFromAngleZ(0.3 + 0.5 * t) * QuatFromAngleX(-0.04);
    p.angvel = ChVector3d(0, 0.05, 0.5);
    return p;
}

Pose GuestPose(int k) {
    double t = k * kDt;
    Pose p;
    p.pos = ChVector3d(-0.1 + 0.5 * t, 0.07 + 0.03 * t, 0.05 - 0.001 * k);
    p.vel = ChVector3d(0.5, 0.03, -0.1);
    p.rot = QuatFromAngleZ(0.6);
    p.angvel = VNULL;
    return p;
}

Pose DozerPose(int k) {
    double t = k * kDt;
    Pose p;
    p.pos = ChVector3d(-0.3 + 0.4 * t, 0.1 - 0.1 * t, 0.05 - 0.0008 * k);
    p.vel = ChVector3d(0.4, -0.1, -0.08);
    p.rot = QuatFromAngleZ(0.3 + 0.2 * t);
    p.angvel = ChVector3d(0, 0, 0.2);
    return p;
}

Pose SlidePose(int k) {
    double t = std::min(k, 20) * kDt;
    Pose p;
    p.pos = ChVector3d(-0.3 + 0.5 * t, 0.1 + 0.2 * t, 0.05 - 0.001 * k);
    p.vel = k < 20 ? ChVector3d(0.5, 0.2, -0.1) : ChVector3d(0, 0, -0.1);
    p.rot = QuatFromAngleZ(0.2);
    p.angvel = VNULL;
    return p;
}

void Impose(std::shared_ptr<ChBody> b, const ChFrame<>& scm, const Pose& p) {
    b->SetRot(scm.GetRot() * p.rot);
    b->SetPos(scm.TransformPointLocalToParent(p.pos));
    b->SetPosDt(scm.TransformDirectionLocalToParent(p.vel));
    b->SetAngVelParent(scm.TransformDirectionLocalToParent(p.angvel));
    b->SetPosDt2(VNULL);
    b->SetAngAccParent(VNULL);
    b->SyncCollisionModels();
}

void Scene(int scene) {
    sorted_sweep = scene == 6;
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    SCMTerrain terrain(&sys, scene == 7);
    ChFrame<> scm;
    if (scene == 2) {
        scm = ChFrame<>(ChVector3d(1, -2, 0.5), QuatFromAngleZ(0.5) * QuatFromAngleX(0.2));
        terrain.SetReferenceFrame(ChCoordsysd(scm.GetPos(), scm.GetRot()));
    }
    if (scene == 1)
        terrain.SetSoilParameters(3e5, 5e4, 0.8, 800, 25, 0.02, 2e7, 2e4);
    else
        terrain.SetSoilParameters(2e5, 0, 1.1, 0, 30, 0.01, 4e7, 3e4);
    terrain.EnableRaycastGpuReference(scene != 8);
    if (scene == 7) {
        terrain.SetTestHeight(0.06);
        terrain.SetColormap(ChColormap::Type::VIRIDIS);
        terrain.SetBoundary(ChAABB(ChVector3d(-0.3, -0.2, -1), ChVector3d(0.6, 0.4, 1)));
    }
    if (scene == 8)
        terrain.SetBoundary(ChAABB(ChVector3d(-0.5, -0.3, -1), ChVector3d(0.3, 0.25, 1)));

    std::vector<std::shared_ptr<ChBody>> bodies;
    if (scene == 5) {
        bodies.push_back(Add(sys, Box(ChVector3d(0.15, 0.1, 0.05))));
        terrain.AddActiveDomain(bodies[0], VNULL, ChVector3d(0.5, 0.4, 0.3));
    } else if (scene == 4 || scene == 6) {
        terrain.EnableBulldozing(true);
        terrain.SetBulldozingParameters(40, 1.2, scene == 6 ? 3 : 0, 2);
        bodies.push_back(Add(sys, Box(ChVector3d(0.15, 0.1, 0.05))));
        terrain.AddActiveDomain(bodies[0], VNULL, ChVector3d(0.5, 0.4, 0.3));
    } else
        bodies.push_back(Add(sys, Wheel(0.3, 0.125, 20)));
    if (scene == 3) {
        terrain.AddActiveDomain(bodies[0], ChVector3d(0.12, 0, -0.1), ChVector3d(0.35, 0.3, 0.5));
        terrain.AddActiveDomain(bodies[0], ChVector3d(-0.1, 0, 0), ChVector3d(0.2, 0.2, 0.2));
        bodies.push_back(Add(sys, Box(ChVector3d(0.15, 0.1, 0.05))));
        terrain.AddActiveDomain(bodies[1], ChVector3d(0.05, 0, 0), ChVector3d(0.2, 0.06, 0.3));
        terrain.AddActiveDomain(bodies[1], ChVector3d(0, 0, -0.6), ChVector3d(0.4, 0.3, 0.2));
    } else if (scene < 4 || scene >= 7) {
        terrain.AddActiveDomain(bodies[0], VNULL, ChVector3d(0.8, 0.5, 0.8));
    }
    if (scene == 1) {
        bodies.push_back(Add(sys, Box(ChVector3d(0.15, 0.1, 0.05))));
        bodies[1]->SetUserData(chrono_types::make_shared<SCMContactableData>(0.4, 500, 25, 0.02));
        terrain.AddActiveDomain(bodies[1], VNULL, ChVector3d(0.5, 0.4, 0.3));
    }
    terrain.Initialize(2.5, 1.5, kDelta);

    for (int k = 0; k < 60; k++) {
        if (scene == 5)
            Impose(bodies[0], scm, SlidePose(k));
        else if (scene == 4 || scene == 6)
            Impose(bodies[0], scm, DozerPose(k));
        else
            Impose(bodies[0], scm, WheelPose(k, scene == 1 ? 0.2 : -0.4, scene == 1 ? -0.3 : 0.05));
        if (scene == 1)
            Impose(bodies[1], scm, BoxPose(k));
        if (scene == 3)
            Impose(bodies[1], scm, GuestPose(k));
        if (scene == 7) {
            terrain.SetPlotType(SCMTerrain::DataPlotType(k % 14), -0.01, 0.06);
            if (k == 25)
                terrain.SetColormap(ChColormap::Type::INFERNO);
            if (k == 30)
                terrain.SetModifiedNodes({{ChVector2i(-6, 1), -0.01}, {ChVector2i(-3, 4), 0.015}, {ChVector2i(10, -5), 0.0},
                                          {ChVector2i(-6, 1), -0.02}});
            if (k == 45)
                terrain.SetCosimulationMode(true);
        }
        sys.DoStepDynamics(kDt);
        if (scene == 8) {
            int outside = 0;
            for (auto& n : terrain.GetModifiedNodes(true)) {
                double x = n.first.x() * kDelta, y = n.first.y() * kDelta;
                outside += x < -0.5 || x > 0.3 || y < -0.3 || y > 0.25;
            }
            out << 10 << ',' << scene << ',' << k << ',' << terrain.GetNumRayCasts() << ',' << outside << '\n';
            continue;
        }
        out << 6 << ',' << scene << ',' << k << ',' << terrain.GetNumRayCasts() << ',' << terrain.GetNumDeformedNodes() << '\n';
        for (size_t b = 0; b < bodies.size(); b++) {
            ChVector3d f(0), t(0);
            terrain.GetContactForceBody(bodies[b], f, t);
            out << 0 << ',' << scene << ',' << k << ',' << b << ',' << f.x() << ',' << f.y() << ',' << f.z() << ','
                << t.x() << ',' << t.y() << ',' << t.z() << '\n';
        }
        auto nodes = terrain.GetModifiedNodes(false);
        std::sort(nodes.begin(), nodes.end(), [](const SCMTerrain::NodeLevel& a, const SCMTerrain::NodeLevel& b) {
            return a.first.y() != b.first.y() ? a.first.y() < b.first.y() : a.first.x() < b.first.x();
        });
        // Bulldozing lists a node once per change; keep one row per node and
        // separate the nodes it raised from the loaded ones.
        nodes.erase(std::unique(nodes.begin(), nodes.end(), [](const SCMTerrain::NodeLevel& a, const SCMTerrain::NodeLevel& b) {
            return a.first == b.first;
        }), nodes.end());
        bool every = scene != 6 || k % 10 == 9;
        size_t loaded_count = nodes.size();
        if (scene == 4 || scene == 6) {
            std::vector<SCMTerrain::NodeLevel> loaded;
            for (auto& n : nodes) {
                auto loc = scm.TransformPointLocalToParent(ChVector3d(n.first.x() * kDelta, n.first.y() * kDelta, 0));
                if (terrain.GetNodeInfo(loc).sigma > 0)
                    loaded.push_back(n);
                else if (every)
                    out << 4 << ',' << scene << ',' << k << ',' << n.first.x() << ',' << n.first.y() << ',' << n.second << '\n';
            }
            out << 5 << ',' << scene << ',' << k << ',' << terrain.GetNumErosionNodes() << '\n';
            loaded_count = loaded.size();
            nodes = every ? loaded : std::vector<SCMTerrain::NodeLevel>();
        }
        out << 1 << ',' << scene << ',' << k << ',' << terrain.GetNumRayHits() << ',' << terrain.GetNumContactPatches()
            << ',' << (every ? nodes.size() : loaded_count) << '\n';
        for (auto& n : nodes) {
            auto loc = scm.TransformPointLocalToParent(ChVector3d(n.first.x() * kDelta, n.first.y() * kDelta, 0));
            auto ni = terrain.GetNodeInfo(loc);
            out << 2 << ',' << scene << ',' << k << ',' << n.first.x() << ',' << n.first.y() << ',' << n.second << ','
                << ni.sinkage << ',' << ni.sinkage_plastic << ',' << ni.sinkage_elastic << ',' << ni.sigma << ','
                << ni.sigma_yield << ',' << ni.kshear << ',' << ni.tau << '\n';
        }
    }
    if (scene == 8)
        return;
    if (scene == 7) {
        // Solid mesh: SetModifiedNodes now updates the normal of each listed
        // vertex (SCMTerrain.cpp:2219). The two nodes are not neighbours, so
        // every face around each one has its current coordinates.
        terrain.SetMeshWireframe(false);
        terrain.SetModifiedNodes({{ChVector2i(-6, 1), -0.03}, {ChVector2i(2, -2), 0.01}});
    }
    if (scene == 7) {
        auto mesh = terrain.GetMesh()->GetMesh();
        auto& v = mesh->GetCoordsVertices();
        auto& n = mesh->GetCoordsNormals();
        auto& c = mesh->GetCoordsColors();
        auto& uv = mesh->GetCoordsUV();
        for (size_t i = 0; i < v.size(); i++)
            out << 7 << ',' << scene << ',' << i << ',' << v[i].x() << ',' << v[i].y() << ',' << v[i].z() << ',' << n[i].x() << ','
                << n[i].y() << ',' << n[i].z() << ',' << c[i].R << ',' << c[i].G << ',' << c[i].B << ',' << uv[i].x() << ','
                << uv[i].y() << '\n';
        std::string obj = std::string(std::getenv("SCM_TMP")) + "/scm.obj";
        terrain.WriteMesh(obj);
        std::ifstream in(obj, std::ios::binary);
        std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        uint64_t hash = 0xcbf29ce484222325ull;
        for (unsigned char ch : text) {
            hash ^= ch;
            hash *= 0x100000001b3ull;
        }
        out << 8 << ',' << scene << ',' << text.size() << ',' << (hash & ((1ull << 48) - 1)) << '\n';
        struct Friction : public ChTerrain::FrictionFunctor {
            float operator()(const ChVector3d& loc) override { return float(0.5 + 0.1 * loc.x() - 0.2 * loc.y()); }
        };
        ChVector3d loc(0.5, 0.25, 0);
        float plain = terrain.GetCoefficientFriction(loc);
        terrain.RegisterFrictionFunctor(chrono_types::make_shared<Friction>());
        out << 9 << ',' << scene << ',' << terrain.GetTestHeight() << ',' << int(terrain.GetColormapType()) << ',' << plain << ','
            << terrain.GetCoefficientFriction(loc) << '\n';
    }
    auto all = terrain.GetModifiedNodes(true);
    std::sort(all.begin(), all.end(), [](const SCMTerrain::NodeLevel& a, const SCMTerrain::NodeLevel& b) {
        return a.first.y() != b.first.y() ? a.first.y() < b.first.y() : a.first.x() < b.first.x();
    });
    for (auto& n : all) {
        auto loc = scm.TransformPointLocalToParent(ChVector3d(n.first.x() * kDelta, n.first.y() * kDelta, 0));
        auto ni = terrain.GetNodeInfo(loc);
        out << 3 << ',' << scene << ',' << n.first.x() << ',' << n.first.y() << ',' << n.second << ','
            << ni.sinkage_plastic << ',' << ni.sigma_yield << ',' << ni.kshear << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 2)
        throw std::runtime_error("usage: reference OUT");
    out.open(argv[1]);
    out << std::setprecision(17);
    SetChronoDataPath(std::string(std::getenv("SCM_DATA")) + "/");
    for (int scene = 0; scene < 9; scene++)
        Scene(scene);
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
SCM_TMP="$tmp" SCM_DATA="$root/data" "$tmp/reference" "$out/terrain-scm.csv"
