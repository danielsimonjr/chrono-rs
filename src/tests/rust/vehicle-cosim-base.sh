#!/usr/bin/env bash
# Usage: bash vehicle-cosim-base.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found
# (Chrono_vehicle_cosim). Needs mpicxx and mpirun (Open MPI). Calls the functions that
# every co-simulation node inherits from ChVehicleCosimBaseNode, on 2 to 6 MPI ranks,
# and the bypass and tire type functions of ChVehicleCosimTireNode.
# Output vehicle-cosim-base.csv, CSV without header:
#   T,type,GetNodeTypeString
#   C,terrain ranks,rank,type,IsCosimNode   after Initialize on five ranks
#   R,world size,tires,rank,result ok,IsFrameworkInitialized,rank and size within the terrain
#     communicator (-1 without one)
#   O,frame,digits,OutputFilename("out/dir","vis","dat",frame,digits)
#   D,folder,suffix,GetOutDirName and then 1 for each folder and file that SetOutDir made:
#     simulation, visualization, images, results.dat
#   P,x,n,w,text   ProgressBar, the text with '|' in place of the carriage return
#   W,case,call,fps,fps after half the calls,step,OnRender calls so far   Render(step); -100: not enabled
#   Y,type,GetTireTypeAsString   and   Z,name,GetTireTypeFromString
#   S,file,GetTireTypeFromSpecfile   files of data/vehicle
#   B,index,mass,radius,width,interface,GetTireMass,GetTireRadius,GetTireWidth
#   G,seq,datatype,count,values...   the messages of SendGeometry for a geometry with every
#     kind of shape and two meshes (datatype 0 int, 1 float, 2 double)
#   H,values...   the geometry that RecvGeometry built from them: the numbers of each part in the
#     order of the messages
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-base.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/base.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <sstream>
#include <string>
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/ChVehicleCosimBaseNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeBypass.h"
using namespace chrono;
using namespace chrono::vehicle;
using Shapes = utils::ChBodyGeometry;

class Node : public ChVehicleCosimBaseNode {
  public:
    Node(NodeType type) : ChVehicleCosimBaseNode("probe"), m_type(type) { SetVerbose(false); }
    NodeType GetNodeType() const override { return m_type; }
    void Synchronize(int, double) override {}
    void Advance(double) override {}
    void OutputData(int) override {}
    void OutputVisualizationData(int) override {}
    void OnRender() override { ++frames; }
    ChSystem* GetSystemPostprocess() const override { return nullptr; }
    using ChVehicleCosimBaseNode::ProgressBar;
    using ChVehicleCosimBaseNode::RecvGeometry;
    using ChVehicleCosimBaseNode::SendGeometry;
    NodeType m_type;
    int frames = 0;
};
class Bypass : public ChVehicleCosimTireNodeBypass {
  public:
    using ChVehicleCosimTireNodeBypass::ChVehicleCosimTireNodeBypass;
    using ChVehicleCosimTireNode::GetInterfaceType;
    using ChVehicleCosimTireNode::GetTireMass;
    using ChVehicleCosimTireNode::GetTireRadius;
    using ChVehicleCosimTireNode::GetTireWidth;
};
using N = ChVehicleCosimBaseNode::NodeType;

std::shared_ptr<ChTriangleMeshConnected> mesh(double s) {
    auto m = chrono_types::make_shared<ChTriangleMeshConnected>();
    m->GetCoordsVertices() = {{0, 0, s}, {s, 0, 0.1}, {0, s, 0.2}, {s, s, -0.3}};
    m->GetCoordsNormals() = {{0, 0, 1}, {0.6, 0, 0.8}};
    m->GetIndicesVertices() = {{0, 1, 2}, {2, 1, 3}};
    m->GetIndicesNormals() = {{0, 0, 1}, {1, 1, 0}};
    return m;
}

// Every message of the last SendGeometry, in a self-send of one rank.
void geometry(Node& node, int me) {
    Shapes g;
    g.materials.push_back(ChContactMaterialData(0.7f, 0.1f, 2e6f, 0.25f, 1e5f, 30.f, 2e5f, 15.f));
    g.materials.push_back(ChContactMaterialData());
    g.coll_boxes.push_back(Shapes::BoxShape({1, 2, 3}, QuatFromAngleZ(0.4), ChVector3d(0.1, 0.2, 0.3), 1));
    g.coll_spheres.push_back(Shapes::SphereShape({-1, 0.5, 0.25}, 0.35, 0));
    g.coll_spheres.push_back(Shapes::SphereShape({3, 0, 0}, 0.05, 1));
    g.coll_cylinders.push_back(Shapes::CylinderShape({0, -1, 0.5}, QuatFromAngleX(-0.7), 0.4, 0.9, 1));
    g.coll_meshes.push_back(Shapes::TrimeshShape(VNULL, QUNIT, mesh(1.5), 1.0, 0.0, 1));
    g.coll_meshes.push_back(Shapes::TrimeshShape(VNULL, QUNIT, mesh(-0.5), 1.0, 0.0, 0));
    // The meshes go to TERRAIN_NODE_RANK whatever the destination: rank 1 sends to itself.
    for (int pass = 0; pass < 2; pass++) {
        node.SendGeometry(g, me);
        if (pass == 1) {
            Shapes r;
            node.RecvGeometry(r, me);
            std::printf("H,%zu,%zu,%zu,%zu,%zu,%zu", r.materials.size(), r.coll_boxes.size(), r.coll_spheres.size(),
                        r.coll_cylinders.size(), r.coll_hulls.size(), r.coll_meshes.size());
            auto d = [](double v) { std::printf(",%.17g", v); };
            for (auto& m : r.materials)
                for (float v : {m.mu, m.cr, m.Y, m.nu, m.kn, m.gn, m.kt, m.gt}) d(v);
            auto v3 = [&](const ChVector3d& v) { d(v.x()), d(v.y()), d(v.z()); };
            auto q4 = [&](const ChQuaterniond& q) { d(q.e0()), d(q.e1()), d(q.e2()), d(q.e3()); };
            for (auto& b : r.coll_boxes) v3(b.pos), q4(b.rot), v3(b.dims), d(b.matID);
            for (auto& s : r.coll_spheres) v3(s.pos), d(s.radius), d(s.matID);
            for (auto& c : r.coll_cylinders) v3(c.pos), q4(c.rot), d(c.radius), d(c.length), d(c.matID);
            for (auto& m : r.coll_meshes) {
                auto& t = *m.trimesh;
                d(t.GetNumVertices()), d(t.GetNumNormals()), d(t.GetNumTriangles()), d(m.matID);
                for (auto& v : t.GetCoordsVertices()) v3(v);
                for (auto& v : t.GetCoordsNormals()) v3(v);
                for (size_t i = 0; i < t.GetIndicesVertices().size(); i++) {
                    auto &a = t.GetIndicesVertices()[i], &b = t.GetIndicesNormals()[i];
                    for (int k : {a.x(), a.y(), a.z(), b.x(), b.y(), b.z()}) d(k);
                }
            }
            std::printf("\n");
            break;
        }
        MPI_Status s;
        for (int k = 0, flag = 1; flag; k++) {
            MPI_Iprobe(me, 0, MPI_COMM_WORLD, &flag, &s);
            if (!flag) break;
            // The datatype of a message follows from its place: dims, 2 materials, 1 + 2 + 1 shapes, then 3 per mesh.
            int kind = k == 0 ? 0 : k < 3 ? 1 : k < 7 ? 2 : (k - 7) % 3 == 1 ? 2 : 0;
            MPI_Datatype t = kind == 0 ? MPI_INT : kind == 1 ? MPI_FLOAT : MPI_DOUBLE;
            int n;
            MPI_Get_count(&s, t, &n);
            std::vector<double> data(n + 1);
            MPI_Recv(data.data(), n, t, me, 0, MPI_COMM_WORLD, &s);
            std::printf("G,%d,%d,%d", k, kind, n);
            for (int i = 0; i < n; i++) {
                if (kind == 0) std::printf(",%d", ((int*)data.data())[i]);
                else if (kind == 1) std::printf(",%.9g", ((float*)data.data())[i]);
                else std::printf(",%.17g", data[i]);
            }
            std::printf("\n");
        }
    }
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int me, size;
    MPI_Comm_rank(MPI_COMM_WORLD, &me);
    MPI_Comm_size(MPI_COMM_WORLD, &size);
    std::string what = argv[1];
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    auto ordered = [&](auto f) {
        for (int r = 0; r < size; r++) {
            if (r == me) f(), std::fflush(stdout);
            MPI_Barrier(MPI_COMM_WORLD);
        }
    };
    if (what == "framework") {
        int tires = std::stoi(argv[3]);
        int ok = cosim::InitializeFramework(tires) == MPI_SUCCESS;
        int r = -1, n = -1;
        if (cosim::GetTerrainIntracommunicator() != MPI_COMM_NULL) {
            MPI_Comm_rank(cosim::GetTerrainIntracommunicator(), &r);
            MPI_Comm_size(cosim::GetTerrainIntracommunicator(), &n);
        }
        std::string all = argv[4];
        FILE* f = std::fopen((all + "." + std::to_string(me)).c_str(), "w");
        std::fprintf(f, "R,%d,%d,%d,%d,%d,%d,%d\n", size, tires, me, ok, (int)cosim::IsFrameworkInitialized(), r, n);
        std::fclose(f);
    } else if (what == "census") {
        // Ranks MBS, terrain, tire, then tires or terrain ranks.
        int terrain = std::stoi(argv[3]);
        N type = me == 0 ? N::MBS_WHEELED : me == 1 || me >= size - (terrain - 1) ? N::TERRAIN : N::TIRE;
        Node node(type);
        node.Initialize();
        FILE* f = std::fopen((std::string(argv[4]) + "." + std::to_string(me)).c_str(), "w");
        std::fprintf(f, "C,%d,%d,%d,%d\n", terrain, me, (int)type, (int)node.IsCosimNode());
        std::fclose(f);
    } else if (me == TERRAIN_NODE_RANK) {
        for (N t : {N::MBS_WHEELED, N::MBS_TRACKED, N::TERRAIN, N::TIRE})
            std::printf("T,%d,%s\n", (int)t, Node(t).GetNodeTypeString().c_str());
        for (int frame : {0, 7, 123456, -1, -42, 2147483647})
            for (int digits : {0, 3, 5, 12})
                std::printf("O,%d,%d,%s\n", frame, digits,
                            ChVehicleCosimBaseNode::OutputFilename("out/dir", "vis", "dat", frame, digits).c_str());
        for (std::string suffix : {"", "_run1"}) {
            Node node(N::TERRAIN);
            std::string dir = argv[3];
            node.SetOutDir(dir, suffix);
            std::string d = node.GetOutDirName();
            std::printf("D,out,%s,%s", suffix.c_str(), ("out" + d.substr(dir.size())).c_str());
            for (std::string p : {"/simulation", "/visualization", "/images", "/results.dat"})
                std::printf(",%d", (int)std::filesystem::exists(d + p));
            std::printf("\n");
        }
        Node node(N::TERRAIN);
        for (unsigned n : {1u, 7u, 99u, 100u, 250u, 1000u})
            for (unsigned w : {50u, 7u, 0u})
                for (unsigned x = 0; x <= n; x += (n > 20 ? 1 + n / 23 : 1)) {
                    std::ostringstream text;
                    auto* old = std::cout.rdbuf(text.rdbuf());
                    node.ProgressBar(x, n, w);
                    std::cout.rdbuf(old);
                    std::string t = text.str();
                    if (!t.empty()) t.back() = '|';
                    std::printf("P,%u,%u,%u,%s\n", x, n, w, t.c_str());
                }
        for (std::string name : {"RIGID", "FLEXIBLE", "BYPASS", "UNKNOWN", "rigid", ""})
            std::printf("Z,%s,%d\n", name.c_str(), (int)ChVehicleCosimTireNode::GetTireTypeFromString(name));
        using T = ChVehicleCosimTireNode::TireType;
        for (T t : {T::RIGID, T::FLEXIBLE, T::BYPASS, T::UNKNOWN})
            std::printf("Y,%d,%s\n", (int)t, ChVehicleCosimTireNode::GetTireTypeAsString(t).c_str());
        for (std::string f : {"cosim/tire/RigidTire_mesh_coarse.json", "hmmwv/tire/HMMWV_RigidTire.json",
                              "hmmwv/tire/HMMWV_ANCF4Tire_Lumped.json", "hmmwv/tire/HMMWV_ReissnerTire.json",
                              "hmmwv/tire/HMMWV_FialaTire.json", "cosim/terrain/rigid.json"}) {
            std::ostringstream text;  // the error text of a file that is no tire
            auto* old = std::cout.rdbuf(text.rdbuf());
            int t = (int)ChVehicleCosimTireNode::GetTireTypeFromSpecfile(GetVehicleDataFile(f));
            std::cout.rdbuf(old);
            std::printf("S,%s,%d\n", f.c_str(), t);
        }
        for (int i : {0, 3}) {
            Bypass b(i, 37.6 + i, 0.4699, 0.254 / (i + 1));
            std::printf("B,%d,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g\n", i, 37.6 + i, 0.4699, 0.254 / (i + 1),
                        (int)b.GetInterfaceType(), b.GetTireMass(), b.GetTireRadius(), b.GetTireWidth());
        }
        geometry(node, me);
    }
    MPI_Finalize();
}
CPP
cat >"$tmp/clock.cpp" <<'CPP'
// One case of the render clock, a static of the process: ./clock CASE FPS SWITCH_FPS STEPS...  The rate changes to SWITCH_FPS after half the steps.
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono_vehicle/cosim/ChVehicleCosimBaseNode.h"
using namespace chrono::vehicle;
struct Node : ChVehicleCosimBaseNode {
    Node() : ChVehicleCosimBaseNode("clock") {}
    NodeType GetNodeType() const override { return NodeType::TERRAIN; }
    void Synchronize(int, double) override {}
    void Advance(double) override {}
    void OutputData(int) override {}
    void OutputVisualizationData(int) override {}
    void OnRender() override { ++frames; }
    chrono::ChSystem* GetSystemPostprocess() const override { return nullptr; }
    int frames = 0;
};
int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    Node node;
    double fps = std::stod(argv[2]), then = std::stod(argv[3]);
    int n = argc - 4;
    if (fps > -100) node.EnableRuntimeVisualization(fps);
    for (int i = 0; i < n; i++) {
        if (i == n / 2 && then > -100) node.EnableRuntimeVisualization(then);
        node.Render(std::stod(argv[4 + i]));
        std::printf("W,%s,%d,%s,%s,%s,%d\n", argv[1], i, argv[2], argv[3], argv[4 + i], node.frames);
    }
    MPI_Finalize();
}
CPP
flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
for p in base clock; do
    mpicxx "${flags[@]}" "$tmp/$p.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/$p"
done
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
{
    "${mpi[@]}" -n 2 "$tmp/base" single "$root/data" "$tmp/out"
    for run in 2:0 3:1 5:2 6:4 4:3; do
        IFS=: read -r ranks tires <<<"$run"
        "${mpi[@]}" -n "$ranks" "$tmp/base" framework "$root/data" "$tires" "$tmp/R$ranks"
        for ((r = 0; r < ranks; r++)); do cat "$tmp/R$ranks.$r"; done
    done
    for terrain in 1 2 3; do
        "${mpi[@]}" -n 5 "$tmp/base" census "$root/data" "$terrain" "$tmp/C$terrain"
        for r in 0 1 2 3 4; do cat "$tmp/C$terrain.$r"; done
    done
    # Case, rate, rate after half the steps (-100: none), steps in s.
    even=$(printf '0.004 %.0s' {1..24})
    "$tmp/clock" 0 100 -100 $even
    "$tmp/clock" 1 0 -100 $even
    "$tmp/clock" 2 -100 -100 $even
    "$tmp/clock" 3 40 200 $even
    "$tmp/clock" 4 25 -3 0.001 0.2 0.001 0.001 0 0.05 0.03 0.001 0.001 0.02 0.3 0.001 0.001 0.001
} > "$out/vehicle-cosim-base.csv"
