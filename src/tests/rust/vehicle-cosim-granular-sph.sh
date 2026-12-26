#!/usr/bin/env bash
# Usage: bash vehicle-cosim-granular-sph.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found (Chrono_vehicle_cosim). Needs mpicxx
# (Open MPI) and the headers of Thrust 2, no CUDA device: sph-host-library.sh runs the kernels of the real
# Chrono::FSI::SPH library on the host with 64-bit Real. Drives the protected interface of the real
# ChVehicleCosimTerrainNodeGranularSPH in one process: OnInitialize with given object shapes, then for each exchange the
# update of every proxy, the query of its force and OnAdvance, with the BODY and the MESH interface.
# Output vehicle-cosim-granular-sph.csv, CSV without header, 17 significant digits:
#   X,scene,exchange,object,position,rotation,velocity,angular velocity    state of a rigid proxy
#   F,scene,exchange,object,point,force,moment                             its force
#   V,scene,exchange,object,vertex positions...,vertex velocities...       state of a mesh proxy
#   N,scene,exchange,object,vertex index,force,...                         its loaded vertices by index: always none
#   A,scene,exchange,object,vertex index,force,...                         the vertices with a force above 1e-5 N in the
#                                                                          accumulator that the FSI interface fills
#   O,scene,exchange,obstacle,position,rotation,velocity,angular velocity  after OnAdvance
#   P,scene,SupportsMeshInterface,length,width,initial height,path points...
#   J,scene,hex    settings.info
#   K,scene,hex    the .dat file of OutputVisualizationData(3), after the last exchange
#   Q,scene,name,hex    a file of OnOutputData(0), whose number counts the calls of the process, or the .csv file of
#                       OutputVisualizationData(0), both before the first exchange, its lines after the first in sorted order: the C++ lists the particles in the order of a
#                       hash set
#   D,scene,initial position,position,velocity,density,pressure    each particle after the last exchange (scene 6: after
#                                                                  the second), sorted by the initial position
# Scenes: 0 patch, a cylinder and an object of a box and a sphere; 1 and 2 patch, a sphere and a cylinder with an
# obstacle that the sphere touches, 1 with a Bullet collision system given to the node and 2 as compiled, without any;
# 3 and 4 patch and mesh proxies, 3 with the vertices numbered in the order of the faces and placed where the first
# exchange has them, 4 with another order and a location that the C++ ignores until the first exchange; 5 particle files;
# 6 the cohesive soil of cohesive.json, three exchanges with a single terrain step between them. A soil without cohesion has no stress in tension. With
# cohesion the stress of a particle in tension has a trace that is rounding noise, and CrmCalcDvDt_D adds a force of
# finite size where that trace is positive: from the second step on the compiled code itself changes with the rounding
# of its compiler options (velocities by 7e-4 m/s), so the particles have no reference after the first step. The forces of
# the third exchange, the first that the cohesion changes, keep five digits.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=mpicxx
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-granular-sph.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/node.cpp" <<'CPP'
#include <mpi.h>
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <thread>
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.h"
using namespace chrono;
using namespace chrono::vehicle;
using chrono::fsi::sph::MarkerGroup;
using Shapes = utils::ChBodyGeometry;
using Terrain = ChVehicleCosimTerrainNodeChrono;
using Node = ChVehicleCosimTerrainNodeGranularSPH;
using Interface = ChVehicleCosimBaseNode::InterfaceType;

// The private CRM terrain of the node: an explicit instantiation may name private members.
CRMTerrain* Node::* terrain_member();
template <CRMTerrain* Node::* M>
struct Reach {
    friend CRMTerrain* Node::* terrain_member() { return M; }
};
template struct Reach<&Node::m_terrain>;

// The protected interface of the base classes; the calls are virtual.
struct Open : Terrain {
    using States = MeshState;
    using Contacts = MeshContact;
    static auto interface() { return &Open::m_interface_type; }
    static auto map() { return &Open::m_obj_map; }
    static auto geometry() { return &Open::m_geometry; }
    static auto mass() { return &Open::m_load_mass; }
    static auto aabb() { return &Open::m_aabb; }
    static auto location() { return &Open::m_init_loc; }
    static auto path() { return &Open::m_path_points; }
    static auto supports() { return &Open::SupportsMeshInterface; }
    static auto initialize() { return &Open::OnInitialize; }
    static auto advance() { return &Open::OnAdvance; }
    static auto output() { return &Open::OnOutputData; }
    static auto system() { return &Open::GetSystem; }
    static auto update_mesh() { return &Open::UpdateMeshProxy; }
    static auto force_mesh() { return &Open::GetForceMeshProxy; }
    static auto update_rigid() { return &Open::UpdateRigidProxy; }
    static auto force_rigid() { return &Open::GetForceRigidProxy; }
};

void print(std::initializer_list<double> v) {
    for (double x : v) std::printf(",%.17g", x);
}
void print(const ChVector3d& v) { print({v.x(), v.y(), v.z()}); }
void print(const ChQuaterniond& q) { print({q.e0(), q.e1(), q.e2(), q.e3()}); }

void hex(const std::string& path, bool sorted) {
    std::ifstream in(path, std::ios::binary);
    std::string text((std::istreambuf_iterator<char>(in)), {});
    if (sorted) {
        std::istringstream lines(text);
        std::vector<std::string> all;
        for (std::string line; std::getline(lines, line);) all.push_back(line);
        if (all.size() > 1) std::sort(all.begin() + 1, all.end());
        text.clear();
        for (auto& line : all) text += line + "\n";
    }
    for (unsigned char c : text) std::printf("%02x", c);
    std::printf("\n");
}

// A sheet of 4 x 3 vertices, bent so that no two faces are parallel.
std::shared_ptr<ChTriangleMeshConnected> sheet(double s, const ChVector3d& at) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 4; i++) {
            double x = (i - 1.5) * s, y = (j - 1) * s;
            m->GetCoordsVertices().push_back(at + ChVector3d(x, y, 0.4 * (x * x + 0.7 * y * y)));
        }
    for (int j = 0; j < 2; j++)
        for (int i = 0; i < 3; i++) {
            int a = 4 * j + i;
            m->GetIndicesVertices().push_back({a, a + 1, a + 5});
            m->GetIndicesVertices().push_back({a, a + 5, a + 4});
        }
    return m;
}

// The same surface with its vertices in the order in which they appear in the faces.
std::shared_ptr<ChTriangleMeshConnected> in_face_order(const ChTriangleMeshConnected& a) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    std::vector<int> number(a.GetNumVertices(), -1);
    for (auto& f : a.GetIndicesVertices()) {
        for (int c = 0; c < 3; c++)
            if (number[f[c]] < 0) {
                number[f[c]] = (int)m->GetCoordsVertices().size();
                m->GetCoordsVertices().push_back(a.GetCoordsVertices()[f[c]]);
            }
        m->GetIndicesVertices().push_back({number[f[0]], number[f[1]], number[f[2]]});
    }
    return m;
}

struct Case {
    int scene;
    Node* node;
    Interface type;
    std::vector<Shapes> shapes;
    std::vector<ChVector3d> start;  // position at the first exchange
    bool placed = false;            // the vertices already stand at the start
    bool bullet = false;
    bool brief = false;  // two terrain steps
};

void run(Case c, const std::string& dir) {
    Terrain& t = *c.node;
    size_t n = c.shapes.size();
    const int exchanges = 12;
    const double dt = 1e-3;
    const ChVector3d velocity(0.8, 0.3, 0), spin(0.2, 2.1, -0.6);
    t.SetVerbose(false);
    const double step = 2.5e-4;
    t.SetStepSize(step);
    t.SetOutDir(dir, std::to_string(c.scene));
    std::string folder = t.GetOutDirName();
    std::filesystem::create_directories(folder + "/simulation");
    std::filesystem::create_directories(folder + "/visualization");
    (t.*Open::interface()) = c.type;
    (t.*Open::mass()).clear();  // 50 zeros from the constructor
    for (size_t i = 0; i < n; i++) {
        (t.*Open::map()).push_back((int)i);
        (t.*Open::geometry()).push_back(chrono_types::make_shared<Shapes>(c.shapes[i]));
        (t.*Open::aabb()).push_back(c.shapes[i].CalculateAABB());
        (t.*Open::mass()).push_back(20 + 5.0 * i);
    }
    (t.*Open::location()) = c.start;
    ChSystem* sys = (t.*Open::system())();
    if (c.bullet) sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    (t.*Open::initialize())((unsigned)n);
    auto sph = (c.node->*terrain_member())->GetFluidSystemSPH();
    double length, width;
    t.GetDimensions(length, width);
    std::printf("P,%d,%d", c.scene, (int)(t.*Open::supports())());
    print({length, width, t.GetInitHeight()});
    for (auto& p : t.*Open::path()) print(p);
    std::printf("\nJ,%d,", c.scene);
    hex(folder + "/settings.info", false);
    (t.*Open::output())(0);
    t.OutputVisualizationData(0);
    // A detached thread writes the files of SaveParticleData.
    std::this_thread::sleep_for(std::chrono::seconds(1));
    std::vector<std::filesystem::path> files;
    for (auto& f : std::filesystem::directory_iterator(folder + "/simulation")) files.push_back(f.path());
    files.push_back(folder + "/visualization/vis_00000.csv");
    std::sort(files.begin(), files.end());
    for (auto& f : files) {
        std::printf("Q,%d,%s,", c.scene, f.filename().c_str());
        hex(f, true);
    }
    auto initial = sph->GetParticlePositions(MarkerGroup::FLUID);
    auto particles = [&]() {
        auto pos = sph->GetParticlePositions(MarkerGroup::FLUID);
        auto vel = sph->GetParticleVelocities(MarkerGroup::FLUID);
        auto rho = sph->GetParticleFluidProperties(MarkerGroup::FLUID);
        std::vector<size_t> order(initial.size());
        for (size_t i = 0; i < order.size(); i++) order[i] = i;
        auto key = [&](size_t i) { return std::array<long, 3>{std::lround(initial[i].x() * 1e6), std::lround(initial[i].y() * 1e6), std::lround(initial[i].z() * 1e6)}; };
        std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return key(a) < key(b); });
        for (size_t i : order) {
            std::printf("D,%d", c.scene);
            print(initial[i]), print(pos[i]), print(vel[i]), print({rho[i].x(), rho[i].y()});
            std::printf("\n");
        }
    };
    std::vector<std::shared_ptr<ChBody>> loose;
    for (auto& b : sys->GetBodies())
        if (b->GetTag() == 100) loose.push_back(b);
    for (int k = 0; k < (c.brief ? 3 : exchanges); k++) {
        double time = k * dt;
        for (size_t i = 0; i < n; i++) {
            ChVector3d v = velocity * (1 - 0.3 * i), w = spin * (1 + 0.5 * i);
            v.z() = -0.9 + 1.2 * k / exchanges;
            ChVector3d p = c.start[i] + ChVector3d(v.x(), v.y(), 0) * time;
            p.z() += -0.9 * time + 0.6 * time * time / (exchanges * dt);
            ChQuaterniond q = QuatFromRotVec(w * time);
            if (c.type == Interface::BODY) {
                BodyState s{p, q, v, w};
                std::printf("X,%d,%d,%zu", c.scene, k, i);
                print(p), print(q), print(v), print(w);
                std::printf("\n");
                (t.*Open::update_rigid())((unsigned)i, s);
                TerrainForce f;
                (t.*Open::force_rigid())((unsigned)i, f);
                std::printf("F,%d,%d,%zu", c.scene, k, i);
                print(f.point), print(f.force), print(f.moment);
                std::printf("\n");
            } else {
                Open::States s;
                for (auto& r : c.shapes[i].coll_meshes[0].trimesh->GetCoordsVertices()) {
                    ChVector3d arm = q.Rotate(c.placed ? r - c.start[i] : r);
                    s.vpos.push_back(p + arm), s.vvel.push_back(v + Vcross(w, arm));
                }
                std::printf("V,%d,%d,%zu", c.scene, k, i);
                for (auto& a : s.vpos) print(a);
                for (auto& a : s.vvel) print(a);
                std::printf("\n");
                (t.*Open::update_mesh())((unsigned)i, s);
                Open::Contacts f;
                (t.*Open::force_mesh())((unsigned)i, f);
                // The node lists the vertices in the order of their addresses.
                std::vector<std::pair<int, ChVector3d>> list;
                for (int j = 0; j < f.nv; j++) list.push_back({f.vidx[j], f.vforce[j]});
                std::sort(list.begin(), list.end(), [](auto& a, auto& b) { return a.first < b.first; });
                std::printf("N,%d,%d,%zu", c.scene, k, i);
                for (auto& e : list) print({(double)e.first}), print(e.second);
                std::printf("\n");
                // The FSI interface adds the fluid forces to an accumulator of each node; the node reads GetForce(),
                // the force of SetForce, which nobody sets.
                auto surface = std::static_pointer_cast<fea::ChContactSurfaceMesh>(sys->GetMeshes()[i]->GetContactSurface(0));
                std::vector<fea::ChNodeFEAxyz*> nodes;
                for (auto& tri : surface->GetTrianglesXYZ())
                    for (int j = 0; j < 3; j++)
                        if (std::find(nodes.begin(), nodes.end(), tri->GetNode(j).get()) == nodes.end()) nodes.push_back(tri->GetNode(j).get());
                std::printf("A,%d,%d,%zu", c.scene, k, i);
                for (size_t j = 0; j < nodes.size(); j++)
                    if (nodes[j]->GetAccumulatedForce(0).Length2() > 1e-10) print({(double)j}), print(nodes[j]->GetAccumulatedForce(0));
                std::printf("\n");
            }
        }
        if (c.brief && k == 1) particles();
        if (c.brief && k == 2) break;
        (t.*Open::advance())(c.brief ? step : dt);
        for (size_t j = 0; j < loose.size(); j++) {
            std::printf("O,%d,%d,%zu", c.scene, k, j);
            print(loose[j]->GetPos()), print(loose[j]->GetRot()), print(loose[j]->GetPosDt()), print(loose[j]->GetAngVelParent());
            std::printf("\n");
        }
    }
    t.OutputVisualizationData(3);
    if (!loose.empty()) {
        std::printf("K,%d,", c.scene);
        hex(folder + "/visualization/vis_00003.dat", false);
    }
    if (!c.brief) particles();
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    std::string data = argv[1], dir = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/");
    ChContactMaterialData soft(0.7f, 0.2f, 1e6f, 0.3f, 4e4f, 60.f, 3e4f, 25.f), hard(0.4f, 0.1f, 5e6f, 0.25f, 9e4f, 80.f, 5e4f, 40.f);
    Shapes wheel, block, ball;
    wheel.materials.push_back(soft), block.materials.push_back(hard), ball.materials.push_back(hard);
    wheel.coll_cylinders.push_back(Shapes::CylinderShape(VNULL, QuatFromAngleX(CH_PI_2), 0.09, 0.1, 0));
    block.coll_boxes.push_back(Shapes::BoxShape(ChVector3d(0.01, 0, 0), QuatFromAngleZ(0.3), ChVector3d(0.1, 0.08, 0.06), 0));
    block.coll_spheres.push_back(Shapes::SphereShape(ChVector3d(0, 0, 0.04), 0.05, 0));
    ball.coll_spheres.push_back(Shapes::SphereShape(VNULL, 0.06, 0));
    run({0, new Node(data + "/patch.json"), Interface::BODY, {wheel, block}, {{0.14, 0.04, 0.19}, {0.36, -0.04, 0.15}}}, dir);
    for (int k = 1; k <= 2; k++) {
        auto node = new Node(data + "/patch.json");
        Terrain::RigidObstacle box;
        box.m_mesh_filename = "block.obj";
        box.m_density = 900;
        box.m_init_pos = ChVector3d(0.34, 0, 0.13);
        box.m_init_rot = QuatFromAngleZ(CH_PI_2);
        box.m_oobb_center = VNULL;
        box.m_oobb_dims = ChVector3d(0.15, 0.15, 0.15);
        box.m_contact_mat = hard;
        node->AddRigidObstacle(box);
        run({k, node, Interface::BODY, {ball, wheel}, {{0.34, 0.01, 0.273}, {0.12, 0.04, 0.19}}, false, k == 1}, dir);
    }
    std::vector<ChVector3d> start = {{0.14, 0, 0.12}, {0.36, 0.02, 0.13}};
    std::vector<Shapes> sheets(2);
    for (int i = 0; i < 2; i++) {
        sheets[i].materials.push_back(soft);
        sheets[i].coll_meshes.push_back(Shapes::TrimeshShape(VNULL, QUNIT, in_face_order(*sheet(i ? 0.05 : 0.07, start[i])), 1.0, 0.0, 0));
    }
    run({3, new Node(data + "/patch.json"), Interface::MESH, sheets, start, true}, dir);
    for (int i = 0; i < 2; i++) sheets[i].coll_meshes[0].trimesh = sheet(i ? 0.05 : 0.07, VNULL);
    run({4, new Node(data + "/patch.json"), Interface::MESH, sheets, start}, dir);
    run({5, new Node(data + "/files.json"), Interface::BODY, {ball}, {{0.2, 0, 0.13}}}, dir);
    Case brief{6, new Node(data + "/cohesive.json"), Interface::BODY, {wheel, block}, {{0.14, 0.04, 0.19}, {0.36, -0.04, 0.15}}};
    brief.brief = true;
    run(brief, dir);
    std::fflush(stdout);
    MPI_Finalize();
}
CPP
mkdir "$tmp/data" "$tmp/out"
cat >"$tmp/data/patch.json" <<'JSON'
{ "Type": "GRANULAR_SPH",
  "Patch dimensions": { "Length": 0.48, "Width": 0.32, "Depth": 0.12 },
  "Granular material": { "Radius": 0.02, "Density": 1700, "Cohesion": 0 } }
JSON
cat >"$tmp/data/cohesive.json" <<'JSON'
{ "Type": "GRANULAR_SPH",
  "Patch dimensions": { "Length": 0.48, "Width": 0.32, "Depth": 0.12 },
  "Granular material": { "Radius": 0.02, "Density": 1700, "Cohesion": 300 } }
JSON
cat >"$tmp/data/files.json" <<'JSON'
{ "Type": "GRANULAR_SPH",
  "Patch data files": { "SPH particles file": "sph.txt", "BCE markers file": "bce.txt", "Path file": "path.txt" },
  "Granular material": { "Radius": 0.02, "Density": 1500, "Cohesion": 0 } }
JSON
python3 - "$tmp/data" <<'PY'
import sys
folder = sys.argv[1]
with open(folder + '/sph.txt', 'w') as sph, open(folder + '/bce.txt', 'w') as bce:
    for i in range(-2, 13):
        for j in range(-6, 7):
            for k in range(-2, 4):
                # A step in the floor along x.
                floor = 1 if i > 5 else 0
                inside = 1 <= i <= 9 and abs(j) <= 3 and floor <= k <= 2 + floor
                if inside:
                    print(i, j, k, file=sph)
                elif not (1 <= i <= 9 and abs(j) <= 3):
                    print(i, j, k, file=bce)
                elif k < floor:
                    print(i, j, k, file=bce)
open(folder + '/path.txt', 'w').write('3 3\n0 0 0\n0.2 0.01 0.02\n0.4 0.05 0.04\n')
# A closed cube of 0.15 m. The fill of ProcessBodyMesh needs a marker on both sides of the center along each axis.
v = [(x, y, z) for z in (-0.075, 0.075) for y in (-0.075, 0.075) for x in (-0.075, 0.075)]
f = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]
with open(folder + '/block.obj', 'w') as obj:
    for p in v:
        print('v', *p, file=obj)
    for t in f:
        print('f', *(i + 1 for i in t), file=obj)
PY
. "$root/src/tests/rust/sph-host-library.sh"
sph_host_library "$tmp/sph"
vehicle=$root/src/chrono_vehicle
mpicxx -O2 -w "${sph_host_flags[@]}" -I"$root/src/chrono/collision/bullet" "$tmp/node.cpp" "$vehicle/terrain/CRMTerrain.cpp" \
    "$vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularSPH.cpp" "$tmp/sph/libsphhost.a" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -lpthread -o "$tmp/node"
# The library reports the color map that it does not find on the same stream.
"$tmp/node" "$tmp/data" "$tmp/out/run" | grep "^[A-Z]," >"$out/vehicle-cosim-granular-sph.csv"
