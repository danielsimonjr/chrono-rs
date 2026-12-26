#!/usr/bin/env bash
# Usage: bash vehicle-cosim-terrain-nodes.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found
# (Chrono_vehicle_cosim). Needs mpicxx (Open MPI). Drives the protected interface of the real
# ChVehicleCosimTerrainNodeRigid and ChVehicleCosimTerrainNodeSCM in one process: OnInitialize
# with given object shapes, then for each exchange the update of every proxy, the query of its
# force and OnAdvance, with the BODY and the MESH interface.
# Output vehicle-cosim-terrain-nodes.csv, CSV without header, 17 significant digits:
#   X,scene,exchange,object,position,rotation,velocity,angular velocity    state of a rigid proxy
#   F,scene,exchange,object,point,force,moment                             its force
#   V,scene,exchange,object,vertex positions...,vertex velocities...       state of a mesh proxy
#   N,scene,exchange,object,vertex index,force,...                         its loaded vertices by index
#   C,scene,exchange,GetNumContacts after OnAdvance
#   O,scene,exchange,obstacle,position,rotation,velocity,angular velocity  after OnAdvance
#   P,scene,SupportsMeshInterface,length,width,initial height,path points...
#   J,scene,hex    settings.info
#   K,scene,hex    the file of OutputVisualizationData(3)
#   L,scene,hex    the file of WriteCheckpoint after the last exchange
# Scenes: 0 to 4 rigid terrain with SMC contact and mesh proxies (Hertz, Hooke, Flores, PlainCoulomb and fixed
# proxies with contact coefficients), 5 rigid terrain with NSC contact and mesh proxies, 6 and 7 rigid terrain with
# a mesh body and a sphere (SMC, NSC), 8 rigid terrain with an obstacle, 9 and 10 SCM with mesh proxies and with
# a cylinder and a sphere, 11 SCM from the checkpoint of scene 10, 12 SCM with an obstacle, 13 as 9 with the vertices
# numbered in the order of the faces, 14 as 13 with an obstacle, 15 as 13 with the sheets bent the other way.
# The proxy radius is 0 in 9 and 13, and 0.008 in 14 and 15. A ray that meets the rounded outer side of an edge meets
# both faces at the same fraction; the C++ then takes the face that its moving broadphase tree lists first, so the
# thick sheets are bent (15) such that the edges of two faces are not reached from below.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-terrain-nodes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/nodes.cpp" <<'CPP'
#include <mpi.h>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <sstream>
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeSCM.h"
using namespace chrono;
using namespace chrono::vehicle;
using Shapes = utils::ChBodyGeometry;
using Terrain = ChVehicleCosimTerrainNodeChrono;
using Interface = ChVehicleCosimBaseNode::InterfaceType;

// The protected interface of the base classes; the calls are virtual.
struct Open : Terrain {
    using States = MeshState;
    using Contacts = MeshContact;
    static auto interface() { return &Open::m_interface_type; }
    static auto map() { return &Open::m_obj_map; }
    static auto geometry() { return &Open::m_geometry; }
    static auto mass() { return &Open::m_load_mass; }
    static auto aabb() { return &Open::m_aabb; }
    static auto path() { return &Open::m_path_points; }
    static auto supports() { return &Open::SupportsMeshInterface; }
    static auto initialize() { return &Open::OnInitialize; }
    static auto advance() { return &Open::OnAdvance; }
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

void file(char kind, int scene, const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    std::string text((std::istreambuf_iterator<char>(in)), {});
    std::printf("%c,%d,", kind, scene);
    for (unsigned char c : text) std::printf("%02x", c);
    std::printf("\n");
}

// The comment of ChVehicleCosimTerrainNodeSCM::CreateMeshProxy says that the faces of the mesh proxies do not collide
// with each other, but the function leaves these collisions on: the first contact then writes at the unset offsets of
// nodes that belong to no mesh, and the process ends with a segmentation fault. The filter does what the comment says.
struct NoFacePairs : ChCollisionSystem::BroadphaseCallback {
    bool OnBroadphase(ChCollisionModel* a, ChCollisionModel* b) override {
        auto face = [](ChCollisionModel* m) { return dynamic_cast<fea::ChContactTriangleXYZ*>(m->GetContactable()) != nullptr; };
        return !(face(a) || face(b));
    }
};

// A sheet of 4 x 3 vertices with one more vertex below its middle, bent so that no two faces are parallel.
std::shared_ptr<ChTriangleMeshConnected> sheet(double s) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    for (int j = 0; j < 3; j++)
        for (int i = 0; i < 4; i++) {
            double x = (i - 1.5) * s, y = (j - 1) * s;
            m->GetCoordsVertices().push_back({x, y, 0.4 * (x * x + 0.7 * y * y)});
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
    Terrain* node;
    Interface type;
    std::vector<Shapes> shapes;
    std::vector<double> mass;
    std::vector<ChVector3d> start;   // position at the first exchange
    ChVector3d velocity;
    ChVector3d spin;
    int exchanges = 24;
    double depth = 0.004;            // amplitude of the vertical motion
};

void run(Case c, const std::string& dir, const std::string& checkpoint = "", int obstacles = 0) {
    Terrain& t = *c.node;
    size_t n = c.shapes.size();
    t.SetVerbose(false);
    t.SetStepSize(1e-3);
    t.SetOutDir(dir, std::to_string(c.scene));
    (t.*Open::interface()) = c.type;
    for (size_t i = 0; i < n; i++) {
        (t.*Open::map()).push_back((int)i);
        (t.*Open::geometry()).push_back(chrono_types::make_shared<Shapes>(c.shapes[i]));
        (t.*Open::aabb()).push_back(c.shapes[i].CalculateAABB());
    }
    (t.*Open::mass()) = c.mass;
    (t.*Open::initialize())((unsigned)n);
    ChSystem* sys = (t.*Open::system())();
    if (c.type == Interface::MESH) sys->GetCollisionSystem()->RegisterBroadphaseCallback(chrono_types::make_shared<NoFacePairs>());
    double length, width;
    t.GetDimensions(length, width);
    std::printf("P,%d,%d", c.scene, (int)(t.*Open::supports())());
    print({length, width, t.GetInitHeight()});
    for (auto& p : t.*Open::path()) print(p);
    std::printf("\n");
    file('J', c.scene, t.GetOutDirName() + "/settings.info");
    std::vector<std::shared_ptr<ChBody>> loose;
    for (auto& b : sys->GetBodies())
        if (b->GetCollisionModel() && b->GetCollisionModel()->GetFamilyGroup() == (1 << 2)) loose.push_back(b);
    if ((int)loose.size() != obstacles) std::printf("obstacles %zu\n", loose.size());
    const double dt = 2e-3;
    for (int k = 0; k < c.exchanges; k++) {
        double time = k * dt;
        for (size_t i = 0; i < n; i++) {
            // Down and up again, sliding and turning.
            double phase = CH_2PI * k / c.exchanges, down = c.depth * (1 - std::cos(phase)) / 2;
            ChVector3d w = c.spin * (1 + 0.5 * i), v = c.velocity * (1 - 0.3 * i);
            v.z() -= c.depth / 2 * std::sin(phase) * CH_2PI / (c.exchanges * dt);
            ChVector3d p = c.start[i] + ChVector3d(c.velocity.x(), c.velocity.y(), 0) * ((1 - 0.3 * i) * time) - ChVector3d(0, 0, down);
            ChQuaterniond q = QuatFromRotVec(w * (0.02 + time));
            if (c.type == Interface::BODY) {
                BodyState s{p, q, v, w};
                std::printf("X,%d,%d,%zu", c.scene, k, i);
                print(p), print(q), print(v), print(w);
                std::printf("\n");
                (t.*Open::update_rigid())((unsigned)i, s);
                if (k > 0) {
                    TerrainForce f;
                    (t.*Open::force_rigid())((unsigned)i, f);
                    std::printf("F,%d,%d,%zu", c.scene, k, i);
                    print(f.point), print(f.force), print(f.moment);
                    std::printf("\n");
                }
            } else {
                Open::States s;
                for (auto& r : c.shapes[i].coll_meshes[0].trimesh->GetCoordsVertices()) {
                    ChVector3d arm = q.Rotate(r);
                    s.vpos.push_back(p + arm), s.vvel.push_back(v + Vcross(w, arm));
                }
                std::printf("V,%d,%d,%zu", c.scene, k, i);
                for (auto& a : s.vpos) print(a);
                for (auto& a : s.vvel) print(a);
                std::printf("\n");
                (t.*Open::update_mesh())((unsigned)i, s);
                if (k > 0) {
                    Open::Contacts f;
                    (t.*Open::force_mesh())((unsigned)i, f);
                    // The SCM node lists the vertices in the order of their addresses.
                    std::vector<std::pair<int, ChVector3d>> list;
                    for (int j = 0; j < f.nv; j++) list.push_back({f.vidx[j], f.vforce[j]});
                    std::sort(list.begin(), list.end(), [](auto& a, auto& b) { return a.first < b.first; });
                    std::printf("N,%d,%d,%zu", c.scene, k, i);
                    for (auto& e : list) print({(double)e.first}), print(e.second);
                    std::printf("\n");
                }
            }
        }
        (t.*Open::advance())(dt);
        std::printf("C,%d,%d,%u\n", c.scene, k, t.GetNumContacts());
        for (size_t j = 0; j < loose.size(); j++) {
            std::printf("O,%d,%d,%zu", c.scene, k, j);
            print(loose[j]->GetPos()), print(loose[j]->GetRot()), print(loose[j]->GetPosDt()), print(loose[j]->GetAngVelParent());
            std::printf("\n");
        }
    }
    t.OutputVisualizationData(3);
    if (c.scene <= 8) file('K', c.scene, t.GetOutDirName() + "/visualization/vis_00003.dat");
    if (!checkpoint.empty()) {
        t.WriteCheckpoint(checkpoint);
        file('L', c.scene, t.GetOutDirName() + "/" + checkpoint);
    }
}

Shapes with_mesh(double s, ChContactMaterialData m) {
    Shapes g;
    g.materials.push_back(m);
    g.coll_meshes.push_back(Shapes::TrimeshShape(VNULL, QUNIT, sheet(s), 1.0, 0.0, 0));
    return g;
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    SetChronoDataPath(std::string(argv[1]) + "/");
    std::string dir = argv[2];
    ChContactMaterialData soft(0.7f, 0.2f, 1e6f, 0.3f, 4e4f, 60.f, 3e4f, 25.f), hard(0.4f, 0.1f, 5e6f, 0.25f, 9e4f, 80.f, 5e4f, 40.f);
    using Rigid = ChVehicleCosimTerrainNodeRigid;
    using Scm = ChVehicleCosimTerrainNodeSCM;
    using Model = ChSystemSMC::ContactForceModel;
    std::vector<Shapes> sheets = {with_mesh(0.08, soft), with_mesh(0.05, hard)};
    Case mesh{0, nullptr, Interface::MESH, sheets, {12, 7}, {{1, 0.3, 0.012}, {2, -0.3, 0.010}}, {0.8, 0.3, 0}, {0.2, 1.1, -0.6}};
    Model models[] = {Model::Hertz, Model::Hooke, Model::Flores, Model::PlainCoulomb, Model::Hertz};
    auto surface = chrono_types::make_shared<ChContactMaterialSMC>();
    surface->SetFriction(0.8f), surface->SetRestitution(0.3f), surface->SetYoungModulus(3e6f), surface->SetPoissonRatio(0.2f);
    surface->SetKn(6e4f), surface->SetGn(50.f), surface->SetKt(4e4f), surface->SetGt(30.f);
    for (int k = 0; k < 5; k++) {
        auto node = new Rigid(4.0, 2.0, ChContactMethod::SMC);
        node->SetContactForceModel(models[k]);
        node->SetMaterialSurface(surface);
        if (k == 4) node->UseMaterialProperties(false), node->SetProxyFixed(true);
        if (k == 1) node->SetProxyContactRadius(0.012);
        mesh.scene = k, mesh.node = node;
        run(mesh, dir);
    }
    auto rough = chrono_types::make_shared<ChContactMaterialNSC>();
    rough->SetFriction(0.8f), rough->SetRestitution(0.0f);
    ChContactMaterialData dry = soft;
    dry.cr = 0;
    auto exact = [](Terrain* t) {
        auto sys = (t->*Open::system())();
        sys->SetSolverType(ChSolver::Type::APGD);
        sys->GetSolver()->AsIterative()->SetMaxIterations(2000);
        sys->GetSolver()->AsIterative()->SetTolerance(0);
    };
    {
        auto node = new Rigid(4.0, 2.0, ChContactMethod::NSC);
        node->SetMaterialSurface(rough);
        exact(node);
        mesh.scene = 5, mesh.node = node, mesh.shapes = {with_mesh(0.08, dry), with_mesh(0.05, dry)};
        run(mesh, dir);
    }
    Shapes wheel, ball;
    wheel.materials.push_back(soft), ball.materials.push_back(hard);
    wheel.coll_cylinders.push_back(Shapes::CylinderShape(VNULL, QuatFromAngleX(CH_PI_2), 0.3, 0.2, 0));
    ball.coll_spheres.push_back(Shapes::SphereShape(VNULL, 0.2, 0));
    Case body{6, nullptr, Interface::BODY, {with_mesh(0.16, soft), ball}, {150, 90}, {{1, 0.3, 0.012}, {2, -0.3, 0.202}}, {0.8, 0.3, 0}, {0, 0.6, 0}};
    {
        auto node = new Rigid(4.0, 2.0, ChContactMethod::SMC);
        node->SetMaterialSurface(surface);
        body.node = node;
        run(body, dir);
    }
    {
        auto node = new Rigid(4.0, 2.0, ChContactMethod::NSC);
        node->SetMaterialSurface(rough);
        exact(node);
        body.scene = 7, body.node = node;
        body.shapes[0].materials[0].cr = 0, body.shapes[1].materials[0].cr = 0;
        run(body, dir);
        body.shapes = {wheel, ball}, body.start[0].z() = 0.301, body.spin.y() = 2.5;
    }
    Terrain::RigidObstacle box;
    box.m_mesh_filename = "models/cube.obj";
    box.m_density = 300;
    box.m_init_rot = QuatFromAngleZ(0.3) * QuatFromAngleX(0.05);
    box.m_oobb_center = VNULL;
    box.m_oobb_dims = ChVector3d(2.1, 2.1, 2.1);
    box.m_contact_mat = hard;
    {
        auto node = new Rigid(4.0, 2.0, ChContactMethod::SMC);
        node->SetMaterialSurface(surface);
        box.m_init_pos = ChVector3d(3, 0.2, 1.056);
        node->AddRigidObstacle(box);
        mesh.scene = 8, mesh.node = node, mesh.shapes = sheets;
        run(mesh, dir, "", 1);
    }
    auto soil = [](Scm* node) { node->SetPropertiesSCM(0.05, 2e6, 0, 1.1, 0, 30, 0.01, 2e8, 3e4); };
    {
        auto node = new Scm(4.0, 2.0);
        soil(node);
        node->SetProxyContactRadius(0);
        Case c = mesh;
        c.scene = 9, c.node = node, c.shapes = {with_mesh(0.16, soft), with_mesh(0.11, hard)}, c.depth = 0.05;
        c.start = {{1, 0.3, 0.02}, {2, -0.3, 0.015}};
        run(c, dir);
        for (auto& g : c.shapes) g.coll_meshes[0].trimesh = in_face_order(*g.coll_meshes[0].trimesh);
        for (int k = 13; k <= 15; k++) {
            c.scene = k, c.node = node = new Scm(4.0, 2.0);
            soil(node);
            node->SetProxyContactRadius(k == 13 ? 0 : 0.008);
            box.m_init_pos = ChVector3d(3.1, 0.2, 1.045);
            if (k == 14) node->AddRigidObstacle(box);
            if (k == 15) {
                for (auto& g : c.shapes)
                    for (auto& v : g.coll_meshes[0].trimesh->GetCoordsVertices()) v.z() = -v.z();
                for (auto& p : c.start) p.z() += 0.03;
            }
            run(c, dir, "", k == 14);
        }
    }
    {
        auto node = new Scm(4.0, 2.0);
        soil(node);
        node->SetProxyContactRadius(0.008);
        Case c = body;
        c.scene = 10, c.node = node, c.depth = 0.05;
        run(c, dir, "../checkpoint.dat");
        auto next = new Scm(4.0, 2.0);
        soil(next);
        next->SetInputFromCheckpoint("../checkpoint.dat");
        c.scene = 11, c.node = next, c.exchanges = 12, c.depth = 0.06;
        c.start[0].x() += 0.1, c.start[1].y() -= 0.05;
        run(c, dir, "../again.dat");
    }
    {
        auto node = new Scm(4.0, 2.0);
        soil(node);
        box.m_init_pos = ChVector3d(3.1, 0.2, 1.045);
        node->AddRigidObstacle(box);
        Case c = body;
        c.scene = 12, c.node = node, c.depth = 0.05;
        run(c, dir, "", 1);
    }
    std::fflush(stdout);
    MPI_Finalize();
}
CPP
# The node records of the soil use double storage (CH_USE_SCM_DOUBLE=ON), as
# the Rust grid does: SCMTerrain.cpp and the SCM node are compiled here with
# that setting, before the library.
mkdir -p "$tmp/chrono_vehicle"
sed -e 's/@CHRONO_SCM_USE_DOUBLE@/#define CHRONO_SCM_USE_DOUBLE/' -e 's/^@\(CHRONO_[A-Z_]*\)@$/#undef \1/' \
    "$root/src/chrono_vehicle/ChConfigVehicle.h.in" >"$tmp/chrono_vehicle/ChConfigVehicle.h"
vehicle=$root/src/chrono_vehicle
mpicxx -std=c++17 -O2 -DNDEBUG -I"$tmp" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/nodes.cpp" "$vehicle/terrain/SCMTerrain.cpp" "$vehicle/cosim/terrain/ChVehicleCosimTerrainNodeSCM.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/nodes"
mkdir "$tmp/out"
"$tmp/nodes" "$root/data" "$tmp/out/run" >"$out/vehicle-cosim-terrain-nodes.csv"
