#!/usr/bin/env bash
# Usage: bash vehicle-cosim-granular-nodes.sh BUILD OUT
# BUILD is a shared, double precision Chrono build with CH_ENABLE_MODULE_VEHICLE=ON, CH_ENABLE_MODULE_VEHICLE_COSIM=ON,
# CH_ENABLE_MODULE_MULTICORE=ON (Thrust, OpenMP), CH_USE_SIMD=OFF (-march=native fuses products and changes the last
# bits, and with them the later contacts) and MPI found. Needs mpicxx (Open MPI).
# Drives the protected interface of the real ChVehicleCosimTerrainNodeGranularOMP in one process and on one OpenMP
# thread: AddRigidObstacle, Settle, OnInitialize with given object shapes, then for each exchange of 1 ms the update of
# every proxy, the query of its force and OnAdvance.
# Output vehicle-cosim-granular-nodes.csv, CSV without header, 17 significant digits:
#   J,scene,hex   the specification file (scenes 0, 2 and 3)
#   K,scene,hex   in this order: the OBJ file of the obstacle (scenes 0, 2 and 3), settings.info, settling_stats.info,
#     and in scene 3 the lines that PrintMeshProxiesUpdateData prints in each UpdateMeshProxy
#   P,scene,SupportsMeshInterface,length,width,particles,contacts of the last settling step   after Settle
#   Q,scene,exchange,GetInitHeight,kinetic energy,height,packing density,depth   exchange -1 after Settle, then after
#     each OnAdvance (CalcTotalKineticEnergy, CalcCurrentHeight, CalculatePackingDensity)
#   X,scene,exchange,object,position,rotation,velocity,angular velocity    state of a rigid proxy
#   F,scene,exchange,object,point,force,moment                             its force
#   V,scene,exchange,object,vertex positions...,vertex velocities...       state of a mesh proxy
#   N,scene,exchange,object,vertex index,force,...                         its loaded vertices by index
#   C,scene,exchange,GetNumContacts after OnAdvance
#   O,scene,exchange,obstacle,OBJ origin,rotation,COM velocity,angular velocity  after OnAdvance, exchange -1 after Settle
#   W,scene,identifier of the first particle,hex   the file of OutputVisualizationData after the last exchange
#   L,scene,hex   the file of WriteCheckpoint after the last exchange
#   B,0,v1,v2,v3,p,coordinates   CalcBarycentricCoords
# Scenes: 0 SMC with an obstacle (a wedge whose inertia has products) that meets the mesh body, a sphere and a mesh body, walls of 0.05 m;
# 1 SMC with every setting from the setters of the class (walls of 0.1 m, no material properties, Hooke, OneStep, a
# regular grid, fixed proxies) and SetSettlingKineticEneryThreshold; 2 NSC with an obstacle (a box) and the bodies of
# scene 0; 3 SMC with the wedge and a mesh object with the MESH interface.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim and Chrono_multicore}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
thrust=${THRUST_INCLUDE_DIR:-$(setting THRUST_INCLUDE_DIR)}
thrust_flags=()
[ -z "$thrust" ] || [ "$thrust" = /usr/include ] || thrust_flags=(-isystem "$thrust")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-granular-nodes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/nodes.cpp" <<'CPP'
#include <mpi.h>
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.h"
using namespace chrono;
using namespace chrono::vehicle;
using Node = ChVehicleCosimTerrainNodeGranularOMP;
using Shapes = utils::ChBodyGeometry;
using Interface = ChVehicleCosimBaseNode::InterfaceType;

void print(std::initializer_list<double> v) {
    for (double x : v) std::printf(",%.17g", x);
}
void print(const ChVector3d& v) { print({v.x(), v.y(), v.z()}); }
void print(const ChQuaterniond& q) { print({q.e0(), q.e1(), q.e2(), q.e3()}); }

void hex(char kind, int scene, const std::string& text) {
    std::printf("%c,%d,", kind, scene);
    for (unsigned char c : text) std::printf("%02x", c);
    std::printf("\n");
}
std::string read(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(in)), {});
}

// A bent sheet of 4 x 3 vertices with spacing s, its faces turned down: a triangle touches spheres on its front side.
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
            m->GetIndicesVertices().push_back({a, a + 5, a + 1});
            m->GetIndicesVertices().push_back({a, a + 4, a + 5});
        }
    return m;
}

struct Case {
    int scene;
    Node* node;
    std::vector<Shapes> shapes;
    std::vector<double> mass;
    std::vector<ChVector3d> start;  // at the first exchange
    int exchanges;
    std::string obstacle;
};

void bed(const Case& c, int exchange) {
    double depth, eta = c.node->CalculatePackingDensity(depth);
    std::printf("Q,%d,%d", c.scene, exchange);
    print({c.node->GetInitHeight(), c.node->CalcTotalKineticEnergy(), c.node->CalcCurrentHeight(), eta, depth});
    std::printf("\n");
}

void loose(const Case& c, int exchange) {
    int j = 0;
    for (auto& b : c.node->GetSystem()->GetBodies())
        if (b->GetName() == "obstacle") {
            std::printf("O,%d,%d,%d", c.scene, exchange, j++);
            // RigidObstacle specifies the OBJ pose. Keep reporting that pose after the
            // body origin moves to its centroid, and retain the COM velocity columns.
            auto obj = b->GetFrameRefToAbs() * b->GetVisualModel()->GetShapeFrame(0);
            print(obj.GetPos()), print(obj.GetRot()), print(b->GetPosDt()), print(b->GetAngVelParent());
            std::printf("\n");
        }
}

void run(Case c, const std::string& dir, Interface type) {
    Node& t = *c.node;
    unsigned n = (unsigned)c.shapes.size();
    t.SetVerbose(false);
    t.SetNumThreads(1);
    t.SetOutDir(dir, std::to_string(c.scene));
    if (!c.obstacle.empty()) hex('K', c.scene, read(GetChronoDataFile(c.obstacle)));
    t.Settle();
    hex('K', c.scene, read(t.GetOutDirName() + "/settings.info"));
    hex('K', c.scene, read(t.GetOutDirName() + "/settling_stats.info"));
    double length, width;
    t.GetDimensions(length, width);
    std::printf("P,%d,%d", c.scene, (int)t.SupportsMeshInterface());
    print({length, width, (double)t.m_num_particles, (double)t.GetNumContacts()});
    std::printf("\n");
    bed(c, -1), loose(c, -1);
    t.m_interface_type = type;
    // The constructor gives the lists other sizes.
    t.m_obj_map.clear(), t.m_geometry.clear();
    for (unsigned i = 0; i < n; i++) t.m_obj_map.push_back((int)i), t.m_geometry.push_back(chrono_types::make_shared<Shapes>(c.shapes[i]));
    t.m_load_mass = c.mass;
    t.OnInitialize(n);
    std::string report;
    const double dt = 1e-3;
    for (int k = 0; k < c.exchanges; k++) {
        double time = k * dt;
        for (unsigned i = 0; i < n; i++) {
            ChVector3d v(0.4 - 0.7 * i, 0.1, -0.35 + 0.1 * i), w(0.3 * i, 1.4 - i, 0.5);
            ChVector3d p = c.start[i] + v * time;
            ChQuaterniond q = QuatFromRotVec(w * time) * QuatFromAngleX(0.06);
            if (type == Interface::BODY) {
                BodyState s{p, q, v, w};
                std::printf("X,%d,%d,%u", c.scene, k, i);
                print(p), print(q), print(v), print(w);
                std::printf("\n");
                t.UpdateRigidProxy(i, s);
                if (k == 0) continue;
                TerrainForce f;
                t.GetForceRigidProxy(i, f);
                std::printf("F,%d,%d,%u", c.scene, k, i);
                print(f.point), print(f.force), print(f.moment);
                std::printf("\n");
                continue;
            }
            Node::MeshState s;
            for (auto& r : c.shapes[i].coll_meshes[0].trimesh->GetCoordsVertices()) {
                ChVector3d arm = q.Rotate(r);
                s.vpos.push_back(p + arm), s.vvel.push_back(v + Vcross(w, arm));
            }
            std::printf("V,%d,%d,%u", c.scene, k, i);
            for (auto& a : s.vpos) print(a);
            for (auto& a : s.vvel) print(a);
            std::printf("\n");
            std::ostringstream text;
            auto* before = std::cout.rdbuf(text.rdbuf());
            t.UpdateMeshProxy(i, s);
            std::cout.rdbuf(before);
            report += text.str();
            if (k == 0) continue;
            Node::MeshContact f;
            t.GetForceMeshProxy(i, f);
            // The node lists the vertices in the order of a hash map.
            std::vector<std::pair<int, ChVector3d>> list;
            for (int j = 0; j < f.nv; j++) list.push_back({f.vidx[j], f.vforce[j]});
            std::sort(list.begin(), list.end(), [](auto& a, auto& b) { return a.first < b.first; });
            std::printf("N,%d,%d,%u", c.scene, k, i);
            for (auto& e : list) print({(double)e.first}), print(e.second);
            std::printf("\n");
        }
        t.OnAdvance(dt);
        std::printf("C,%d,%d,%u\n", c.scene, k, t.GetNumContacts());
        bed(c, k), loose(c, k);
    }
    if (type == Interface::MESH) hex('K', c.scene, report);
    // Body 0 is the container; the particles follow it.
    t.OutputVisualizationData(3);
    std::printf("W,%d,%d,", c.scene, t.GetSystem()->GetBodies()[1]->GetIdentifier());
    for (unsigned char b : read(t.GetOutDirName() + "/visualization/vis_00003.dat")) std::printf("%02x", b);
    std::printf("\n");
    t.WriteCheckpoint("checkpoint.dat");
    hex('L', c.scene, read(t.GetOutDirName() + "/checkpoint.dat"));
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    std::string dir = argv[1];
    SetChronoDataPath(dir + "/");
    ChContactMaterialData soft(0.7f, 0.2f, 1e6f, 0.3f, 4e4f, 60.f, 3e4f, 25.f), hard(0.4f, 0.1f, 5e6f, 0.25f, 9e4f, 80.f, 5e4f, 40.f);
    Shapes ball, plate;
    ball.materials.push_back(hard), plate.materials.push_back(soft);
    ball.coll_spheres.push_back(Shapes::SphereShape(VNULL, 0.05, 0));
    plate.coll_meshes.push_back(Shapes::TrimeshShape(VNULL, QUNIT, sheet(0.045), 1.0, 0.0, 0));
    ChVehicleCosimTerrainNodeChrono::RigidObstacle rock;
    rock.m_mesh_filename = "wedge.obj";
    rock.m_density = 900;
    rock.m_init_pos = ChVector3d(0.315, 0.02, 0.1355);
    rock.m_init_rot = QuatFromAngleZ(0.4);
    rock.m_oobb_center = VNULL, rock.m_oobb_dims = ChVector3d(0.1, 0.1, 0.1);
    rock.m_contact_mat = hard;
    {
        auto node = new Node(ChContactMethod::SMC, dir + "/smc.json");
        node->SetStepSize(1e-4), node->SetSettlingTime(5e-4), node->EnableSettlingOutput(true, 4000), node->SetWallThickness(0.05);
        rock.m_init_pos.x() = 0.29;  // over the edge of the sheet
        node->AddRigidObstacle(rock);
        rock.m_init_pos.x() = 0.315;
        run({0, node, {ball, plate}, {8, 5}, {{0.06, 0.01, 0.1553}, {0.17, -0.01, 0.1085}}, 20, "wedge.obj"}, dir + "/out", Interface::BODY);
    }
    {
        auto node = new Node(0.36, 0.2, ChContactMethod::SMC);
        auto surface = chrono_types::make_shared<ChContactMaterialSMC>();
        surface->SetFriction(0.8f), surface->SetRestitution(0.1f), surface->SetKn(1e5f), surface->SetGn(1e2f), surface->SetKt(1e5f), surface->SetGt(1e2f);
        node->SetGranularMaterial(0.02, 2000), node->SetMaterialSurface(surface), node->SetWallThickness(0.1);
        node->UseMaterialProperties(false);
        node->SetContactForceModel(ChSystemSMC::ContactForceModel::Hooke);
        node->SetTangentialDisplacementModel(ChSystemSMC::TangentialDisplacementModel::OneStep);
        node->SetSamplingMethod(utils::SamplingType::REGULAR_GRID, 0.12, 1.001, false);
        node->SetProxyContactRadius(0.003), node->SetProxyFixed(true);
        node->SetStepSize(5e-4), node->SetSettlingKineticEneryThreshold(1.5e-3);
        run({1, node, {ball, plate}, {8, 5}, {{0.06, 0.01, 0.17}, {0.17, -0.01, 0.123}}, 20, ""}, dir + "/out", Interface::BODY);
    }
    {
        auto node = new Node(ChContactMethod::NSC, dir + "/nsc.json");
        rock.m_mesh_filename = "box.obj";
        rock.m_contact_mat.cr = 0;
        ball.materials[0].cr = 0, plate.materials[0].cr = 0;
        node->SetStepSize(5e-4), node->SetSettlingTime(1e-3);
        node->AddRigidObstacle(rock);
        run({2, node, {ball, plate}, {8, 5}, {{0.06, 0.01, 0.1553}, {0.17, -0.01, 0.1085}}, 12, "box.obj"}, dir + "/out", Interface::BODY);
    }
    {
        auto node = new Node(ChContactMethod::SMC, dir + "/smc.json");
        rock.m_mesh_filename = "wedge.obj";
        rock.m_contact_mat = hard;
        node->SetStepSize(1e-4), node->SetSettlingTime(5e-4);
        node->AddRigidObstacle(rock);
        plate.materials[0] = soft;
        run({3, node, {plate}, {6}, {{0.17, -0.01, 0.1085}}, 20, "wedge.obj"}, dir + "/out", Interface::MESH);
    }
    const ChVector3d v1(0.3, -0.2, 0.5), v2(1.1, 0.4, 0.2), v3(-0.4, 0.9, 0.8);
    for (auto& a : {ChVector3d(0.2, 0.5, 0.3), ChVector3d(1, 0, 0), ChVector3d(-0.25, 1.5, -0.25)}) {
        // A point of the plane, and one off it.
        for (double off : {0.0, 0.3}) {
            ChVector3d p = v1 * a.x() + v2 * a.y() + v3 * a.z() + Vcross(v2 - v1, v3 - v1) * off;
            std::printf("B,0"), print(v1), print(v2), print(v3), print(p), print(Node::CalcBarycentricCoords(v1, v2, v3, p));
            std::printf("\n");
        }
    }
    MPI_Finalize();
    return 0;
}
CPP

spec() {  # friction model lines as vehicle-cosim-granular-omp.sh: normal model, tangential model, restitution
    cat <<JSON
{
    "Type": "GRANULAR_OMP",
    "Patch dimensions": { "Length": 0.4, "Width": 0.2 },
    "Granular material": { "Radius": 0.02, "Density": 2000 },
    "Material properties": {
        "Coefficient of friction": 0.9, "Coefficient of restitution": $3, "Young modulus": 8e5, "Poisson ratio": 0.3,
        "Cohesion pressure": 20, "Kn": 1e5, "Gn": 1e2, "Kt": 1e5, "Gt": 1e2
    },
    "Particle generation": { "Sampling method": "HCP_PACK", "Separation factor": 1.001, "Initial height": 0.12, "Initialize in layers": false },
    "Simulation settings": {
        "Normal contact model": "$1", "Tangential displacement model": "$2", "Use material properties": true,
        "Proxy contact radius": 0.002, "Fix proxies": false
    }
}
JSON
}
spec Hertz MultiStep 0.1 >"$tmp/smc.json"
spec Hertz MultiStep 0 >"$tmp/nsc.json"
# A wedge with a sloped top and a box, both around the origin, counterclockwise from outside.
cat >"$tmp/wedge.obj" <<'OBJ'
v -0.05 -0.03 -0.03
v 0.05 -0.03 -0.03
v 0.05 0.04 -0.03
v -0.05 0.04 -0.03
v -0.05 -0.03 0.01
v 0.05 -0.03 0.04
v 0.05 0.04 0.05
v -0.05 0.04 0.02
f 1 3 2
f 1 4 3
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 2 3 7
f 2 7 6
f 3 4 8
f 3 8 7
f 4 1 5
f 4 5 8
OBJ
awk '$1 == "v" { print "v", $2, $3 < 0 ? -0.035 : 0.035, $4 < 0 ? -0.03 : 0.03; next } { print }' "$tmp/wedge.obj" >"$tmp/box.obj"

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       "${thrust_flags[@]}" -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -fopenmp
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -fno-access-control "$tmp/nodes.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_multicore -lChrono_core -o "$tmp/nodes"
{
    for s in 0 3; do echo "J,$s,$(od -An -v -tx1 "$tmp/smc.json" | tr -d ' \n')"; done
    echo "J,2,$(od -An -v -tx1 "$tmp/nsc.json" | tr -d ' \n')"
    (cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "$tmp/nodes" "$tmp") | grep -E '^[A-Z],'
} >"$out/vehicle-cosim-granular-nodes.csv"
