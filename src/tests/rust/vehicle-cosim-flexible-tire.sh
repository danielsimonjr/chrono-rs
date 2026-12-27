#!/usr/bin/env bash
# Usage: bash vehicle-cosim-flexible-tire.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found, so that Chrono_vehicle_cosim exists.
# Needs mpicxx and mpirun (Open MPI).
# Runs the real ChVehicleCosimTireNodeFlexible on rank 2 against scripted ranks. Rank 0 sends the spindle location
# (0.4, 0.2, R - 1e-3) m, with R the tire radius, the load 150 kg and, at synchronization k = 0, 1.. and t = k ms, a
# spindle that starts to roll: position (0.4 + 10 t^2, 0.2 + t^2, R - 1e-3 - 30 t^2) m, rotation Qz(3 t^2) Qy(20 t^2)
# and the velocities of that motion. Rank 1 answers the vertices with a penalty floor at z = 0: on every vertex below it the
# force (-40 vx, -40 vy, -2e5 z - 50 vz) N, with one entry for each half of it on an odd vertex, so that a vertex
# comes twice. Exchanges of 1 ms, node step 0.4 ms (two steps of 0.4 ms and one of 0.2 ms) unless noted. Cases, from the
# files of data/vehicle with 8 divisions of the circumference and 1 (bead), 1 (sidewall) and 2 (tread) elements across:
#   0 hmmwv/tire/HMMWV_ANCF4Tire.json      1 hmmwv/tire/HMMWV_ANCF8Tire.json, both with 4 divisions, 1 tread element
#     and 3 exchanges of one step (the compiled iteration of case 0 uses its 50 iterations in every step)
#   2 cosim/tire/ReissnerTire.json         3 cosim/tire/ReissnerTire_lugs.json, 4 lug copies
#   4 as case 2 without tire pressure (EnableTirePressure(false))
# Case 1 fixes the nodes that no element uses (the centres of the 8-node shells) and replaces the ChSolverSparseQR of
# the node by ChSolverSparseLU: with the default pivot threshold of Eigen::SparseQR the first step stops unconverged at
# 50 iterations and the spindle force then depends on the columns that the factorization drops.
# Output vehicle-cosim-flexible-tire.csv, CSV without header, 17 significant digits, the rows of each case after
# "C,case,exchanges,node step":
#   J,case,hex   the tire file
#   M,2,seq,op,peer,tag,datatype,count,values...   every MPI call of the node (vehicle-cosim-pmpi.h)
#   T,mass,radius,width,type   GetTireMass, GetTireRadius, GetTireWidth and GetTireType
#   K,0,hex   mesh_info.dat
#   L,frame,hex; V,frame,hex   mesh_state and terrain_force after the first (frame 1) and the last exchange (frame 2)
#   K,1,hex   results.dat          K,2,hex   the console line of PrintLowestNode after the last exchange
#   K,3,hex   PrintContactData of the forces (1.5, -2, 1e-9) and (123456.789, 0, 3) N on the vertices 4 and 17
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-flexible-tire.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

cat >"$tmp/main.cpp" <<'CPP'
#include <mpi.h>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/cosim/ChVehicleCosimOtherNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeFlexible.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFEATire.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();
FILE* trace_file();

// Access to the private printers of the node through explicit instantiations.
using Node = ChVehicleCosimTireNodeFlexible;
using Lowest = void (Node::*)();
using Print = void (Node::*)(const std::vector<ChVector3d>&, const std::vector<int>&);
Lowest lowest();
Print print();
template <Lowest M>
struct OpenLowest {
    friend Lowest lowest() { return M; }
};
template <Print M>
struct OpenPrint {
    friend Print print() { return M; }
};
std::shared_ptr<ChFEATire>& tire(Node& n);
template <std::shared_ptr<ChFEATire> Node::*M>
struct OpenTire {
    friend std::shared_ptr<ChFEATire>& tire(Node& n) { return n.*M; }
};
template struct OpenTire<&Node::m_tire_def>;
template struct OpenLowest<&Node::PrintLowestNode>;
template struct OpenPrint<&Node::PrintContactData>;

struct Query : ChVehicleCosimTireNode {
    static ChSystem* System(ChVehicleCosimTireNode& n) { return n.*(&Query::m_system); }
    static double Mass(const ChVehicleCosimTireNode& n) { return (n.*(&Query::GetTireMass))(); }
    static double Radius(const ChVehicleCosimTireNode& n) { return (n.*(&Query::GetTireRadius))(); }
    static double Width(const ChVehicleCosimTireNode& n) { return (n.*(&Query::GetTireWidth))(); }
};
struct Geometry : ChVehicleCosimBaseNode {
    static void Receive(utils::ChBodyGeometry& g, const ChVehicleCosimBaseNode& n) {
        (n.*(&Geometry::RecvGeometry))(g, 2);
    }
};

static void census(ChVehicleCosimBaseNode::NodeType type) {
    int all[3];
    int mine = static_cast<int>(type);
    MPI_Allgather(&mine, 1, MPI_INT, all, 1, MPI_INT, MPI_COMM_WORLD);
}

static int steps;

static void spindle(double radius) {
    MPI_Status s;
    census(ChVehicleCosimBaseNode::NodeType::MBS_WHEELED);
    double z = radius - 1e-3;
    double location[3] = {0.4, 0.2, z};
    MPI_Send(location, 3, MPI_DOUBLE, 2, 0, MPI_COMM_WORLD);
    double info[6];
    MPI_Recv(info, 3, MPI_DOUBLE, 2, 0, MPI_COMM_WORLD, &s);
    double load = 150;
    MPI_Send(&load, 1, MPI_DOUBLE, 2, 0, MPI_COMM_WORLD);
    for (int k = 0; k < steps; k++) {
        double t = k * 1e-3;
        auto yaw = QuatFromAngleZ(3 * t * t);
        auto q = yaw * QuatFromAngleY(20 * t * t);
        auto w = ChVector3d(0, 0, 6 * t) + yaw.Rotate(ChVector3d(0, 40 * t, 0));
        double x[13] = {0.4 + 10 * t * t, 0.2 + t * t, z - 30 * t * t, q.e0(), q.e1(), q.e2(), q.e3(),
                        20 * t, 2 * t, -60 * t, w.x(), w.y(), w.z()};
        MPI_Send(x, 13, MPI_DOUBLE, 2, k, MPI_COMM_WORLD);
        MPI_Recv(info, 6, MPI_DOUBLE, 2, k, MPI_COMM_WORLD, &s);
    }
}

static void terrain() {
    MPI_Status s;
    census(ChVehicleCosimBaseNode::NodeType::TERRAIN);
    char mesh;
    MPI_Recv(&mesh, 1, MPI_CHAR, 2, 0, MPI_COMM_WORLD, &s);
    if (mesh != 1)
        MPI_Abort(MPI_COMM_WORLD, 1);
    ChVehicleCosimOtherNode other;
    utils::ChBodyGeometry geometry;
    Geometry::Receive(geometry, other);
    double load;
    MPI_Recv(&load, 1, MPI_DOUBLE, 2, 0, MPI_COMM_WORLD, &s);
    for (int k = 0; k < steps; k++) {
        int count;
        MPI_Probe(2, k, MPI_COMM_WORLD, &s);
        MPI_Get_count(&s, MPI_DOUBLE, &count);
        std::vector<double> x(count);
        MPI_Recv(x.data(), count, MPI_DOUBLE, 2, k, MPI_COMM_WORLD, &s);
        int n = count / 6;
        std::vector<int> index;
        std::vector<double> force;
        for (int i = 0; i < n; i++) {
            const double* p = &x[3 * i];
            const double* v = &x[3 * n + 3 * i];
            if (p[2] >= 0)
                continue;
            double f[3] = {-40 * v[0], -40 * v[1], -2e5 * p[2] - 50 * v[2]};
            int parts = i % 2 ? 2 : 1;
            for (int j = 0; j < parts; j++) {
                index.push_back(i);
                for (double c : f)
                    force.push_back(c / parts);
            }
        }
        MPI_Send(index.data(), (int)index.size(), MPI_INT, 2, k, MPI_COMM_WORLD);
        MPI_Send(force.data(), (int)force.size(), MPI_DOUBLE, 2, k, MPI_COMM_WORLD);
    }
}

// Fix or free the nodes without an element.
static void fix_unused(Node& node, bool fixed) {
    auto mesh = tire(node)->GetMesh();
    std::set<fea::ChNodeFEAbase*> used;
    for (auto& e : mesh->GetElements())
        for (unsigned int i = 0; i < e->GetNumNodes(); i++)
            used.insert(e->GetNode(i).get());
    for (auto& n : mesh->GetNodes())
        if (!used.count(n.get()))
            n->SetFixed(fixed);
    mesh->Setup();
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    const int scene = std::stoi(argv[1]);
    const std::string out = argv[2];
    steps = std::stoi(argv[5]);
    trace_open(out);
    cosim::InitializeFramework(1);
    if (rank == 0) {
        spindle(std::stod(argv[4]));
    } else if (rank == 1) {
        terrain();
    } else {
        auto node = new Node(0, argv[3]);
        node->EnableTirePressure(scene != 4);
        node->SetVerbose(false);
        node->SetStepSize(std::stod(argv[6]));
        node->SetOutDir(out + "_dir", "");
        node->Initialize();
        if (scene == 1)
            Query::System(*node)->SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        std::fprintf(trace_file(), "T,%.17g,%.17g,%.17g,%d\n", Query::Mass(*node), Query::Radius(*node),
                     Query::Width(*node), (int)node->GetTireType());
        int frame = 0;
        for (int k = 0; k < steps; k++) {
            if (scene == 1)
                fix_unused(*node, true);
            node->Synchronize(k, k * 1e-3);
            node->Advance(1e-3);
            // The files count the coordinates of the free nodes, but hold those of all nodes.
            if (scene == 1)
                fix_unused(*node, false);
            if (k == 0 || k == steps - 1)
                node->OutputData(frame++);
        }
        FILE* text = std::fopen((out + ".lowest").c_str(), "w");
        std::ostringstream console;
        auto old = std::cout.rdbuf(console.rdbuf());
        (node->*lowest())();
        std::fputs(console.str().c_str(), text);
        std::fclose(text);
        console.str("");
        (node->*print())({{1.5, -2, 1e-9}, {123456.789, 0, 3}}, {4, 17});
        text = std::fopen((out + ".contact").c_str(), "w");
        std::fputs(console.str().c_str(), text);
        std::fclose(text);
        std::cout.rdbuf(old);
    }
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/main.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/nodes"
# The node takes up to four threads, which race for the first use of the shared Reissner damping: give it one processor.
printf '#!/bin/sh\n[ "$OMPI_COMM_WORLD_RANK" = 2 ] && exec taskset -c 0 "$@"\nexec "$@"\n' > "$tmp/pinned"
chmod +x "$tmp/pinned"
mpi=(mpirun --oversubscribe --bind-to none)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
hex() { od -An -v -tx1 "$1" | tr -d ' \n'; }
# Set the element counts of a tire file: bead, sidewall, tread, circumference, lug copies.
tire() {
    awk -v n="$2" 'BEGIN { split(n, count, " ") }
        /"Number Elements" *:/ { i++; sub(/:.*/, ": " count[i]) }
        /"Number Elements Circumference"/ { sub(/:.*/, ": " count[4] ",") }
        /"Number Lugs Copies"/ { sub(/:.*/, ": " count[5] ",") }
        { print }' "$root/data/vehicle/$1"
}
run() {
    local c=$1 radius dir
    tire "$2" "$3" > "$tmp/tire$c.json"
    radius=$(sed -n 's/.*"Tire Radius" *: *\([0-9.]*\).*/\1/p' "$tmp/tire$c.json")
    (cd "$tmp" && OMPI_MCA_btl=self,vader OMPI_MCA_mpi_yield_when_idle=1 "${mpi[@]}" -n 3 "$tmp/pinned" "$tmp/nodes" "$c" "$tmp/run$c" "$tmp/tire$c.json" "$radius" "$4" "$5" > "$tmp/run$c.log")
    dir=$(ls -d "$tmp/run${c}_dir"/*)
    echo "C,$c,$4,$5"
    echo "J,$c,$(hex "$tmp/tire$c.json")"
    cat "$tmp/run$c.2"
    echo "K,0,$(hex "$dir/mesh_info.dat")"
    echo "L,1,$(hex "$dir/simulation/mesh_state_00001.dat")"
    echo "V,1,$(hex "$dir/simulation/terrain_force_00001.dat")"
    echo "L,2,$(hex "$dir/simulation/mesh_state_00002.dat")"
    echo "V,2,$(hex "$dir/simulation/terrain_force_00002.dat")"
    echo "K,1,$(hex "$dir/results.dat")"
    echo "K,2,$(hex "$tmp/run$c.lowest")"
    echo "K,3,$(hex "$tmp/run$c.contact")"
}
{
    run 0 hmmwv/tire/HMMWV_ANCF4Tire.json "1 1 1 4" 3 1e-3
    run 1 hmmwv/tire/HMMWV_ANCF8Tire.json "1 1 1 4" 3 1e-3
    run 2 cosim/tire/ReissnerTire.json "1 1 2 8" 6 4e-4
    run 3 cosim/tire/ReissnerTire_lugs.json "1 1 2 8 4" 6 4e-4
    run 4 cosim/tire/ReissnerTire.json "1 1 2 8" 6 4e-4
} > "$out/vehicle-cosim-flexible-tire.csv"
