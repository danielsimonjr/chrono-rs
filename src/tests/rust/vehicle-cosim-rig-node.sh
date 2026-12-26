#!/usr/bin/env bash
# Usage: bash vehicle-cosim-rig-node.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON, CH_ENABLE_MODULE_ROBOT_MODELS=ON and MPI found, so
# that Chrono_vehicle_cosim exists with the rover nodes.
# Needs mpicxx and mpirun (Open MPI).
# Runs the real wheeled MBS nodes on rank 0 against scripted ranks: rank 1 sends the terrain height 0.05 m, the patch
# 6 m x 2 m and a path, every other rank sends the tire (mass, radius 0.45 m, width 0.25 m) and, at synchronization k,
# the force (200 sin(0.05 k), 60 cos(0.03 k), W + 40 sin(0.2 k)) N and the moment (5, -20 sin(0.05 k), 3) N m on its
# spindle, with W = 9.81 times the load that the node sent. 60 steps of 1 ms, node step 0.7 ms (two substeps). Cases:
#   0 ChVehicleCosimRigNode, 100 kg, toe angle 0.2 rad, at (1, 0.1, 0.425) m, tire 37.6 kg, a path of four points,
#     ChVehicleCosimDBPRigImposedSlip, SET_ANG_VEL 2 rad/s, slip 0.25;
#   1 ChVehicleCosimRigNode, 0.5 kg (raised to 2 kg), toe angle -0.35 rad, tire 5 kg, no path,
#     ChVehicleCosimDBPRigImposedAngVel, 3 rad/s, force rate 400 N/s;
#   2 as case 0 with a chassis fixed to ground (SetChassisFixed), no toe angle and the rig of case 1;
#   3 ChVehicleCosimWheeledVehicleNode with the JSON HMMWV of vehicle-cosim-wheeled.sh, a fixed chassis, four tires of
#     37.6 kg, no driver and no rig, at (3, 0, 0.45) m.
#   The rover nodes, at (1, 0.5, 0.6) m and yaw 0.3 rad with tires of 37.6 kg, take 40 steps:
#   4 ChVehicleCosimViperNode, speed driver (ramp 0.02 s, 1.5 rad/s), steering 0.1 rad, lift 0.05 rad, no rig;
#   5 the same rover with the rig of case 0, whose driver replaces the speed driver;
#   6 ChVehicleCosimCuriosityNode, DC motor control, steering 0.1 rad, no rig;
#   7 ChVehicleCosimCuriosityNode, the speed driver and the rig of case 1;
#   8 ChVehicleCosimViperNode, DC motor control and a chassis fixed to ground.
#   The Barzilai-Borwein solver of the node gets 4096 sweeps and the tolerance 1e-14 after Initialize, a converged run:
#   with the 100 sweeps and 1e-10 of the node the carrier misses its speed command by up to 3.6e-9 m/s.
#   The rigs have the filter windows 0.02 s (drawbar pull) and 0.05 s (slip) and the ramping intervals 0.01 s and 0.02 s.
# Output vehicle-cosim-rig-node.csv (cases 0 to 3) and vehicle-cosim-rover-node.csv (cases 4 to 8), CSV without header,
# 17 significant digits, the rows of each case after "C,case":
#   M,0,seq,op,peer,tag,datatype,count,values...   every MPI call of rank 0 (vehicle-cosim-pmpi.h)
#   P,t,xyz   GetPath()->Eval(t) for t = 0, 0.125, ..., 1   (a case with a path)
#   Q,spindles,then per spindle GetSpindleLoad, the mass of GetSpindleBody and its fixed flag, then the fixed flag of
#     GetChassisBody   (after Initialize)
#   S,step,time,then per spindle GetSpindleBody position xyz, rotation e0..e3, GetPosDt and GetAngVelParent,
#     then the same of GetChassisBody   (after every step)
#   W,tokens of a line of settings.info   (cases 0 to 2)
#   R,values of a line of results.dat; F,frame,values of a line of data_0000{frame}.dat   (not case 3, OutputData at
#     steps 1, 20, 40 and 60; the last four values of an R row are wall-clock times)
#   D,values of a line of DBP.dat   (cases with a rig)
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-rig-node.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

cat >"$tmp/main.cpp" <<'CPP'
#include <mpi.h>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimCuriosityNode.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimRigNode.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimViperNode.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimWheeledVehicleNode.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();
FILE* trace_file();

// The protected queries of the base class, called on the node of rank 0.
struct Query : ChVehicleCosimWheeledMBSNode {
    using B = ChVehicleCosimWheeledMBSNode;
    static std::shared_ptr<ChBody> Spindle(const B& n, unsigned int i) { return (n.*(&Query::GetSpindleBody))(i); }
    static std::shared_ptr<ChBody> Chassis(const B& n) { return (n.*(&Query::GetChassisBody))(); }
    static double Load(const B& n, unsigned int i) { return (n.*(&Query::GetSpindleLoad))(i); }
    static unsigned int Count(const B& n) { return (n.*(&Query::GetNumSpindles))(); }
};

static void state(const ChBody& b) {
    auto p = b.GetPos();
    auto q = b.GetRot();
    auto v = b.GetPosDt();
    auto w = b.GetAngVelParent();
    std::fprintf(trace_file(), ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", p.x(),
                 p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z());
}

static void census(ChVehicleCosimBaseNode::NodeType type) {
    int size;
    MPI_Comm_size(MPI_COMM_WORLD, &size);
    std::vector<int> all(size);
    int mine = static_cast<int>(type);
    MPI_Allgather(&mine, 1, MPI_INT, all.data(), 1, MPI_INT, MPI_COMM_WORLD);
}

static void terrain(int steps, bool path) {
    MPI_Status s;
    census(ChVehicleCosimBaseNode::NodeType::TERRAIN);
    double dims[3] = {0.05, 6, 2};
    MPI_Send(dims, 3, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD);
    std::vector<double> points;
    if (path)
        points = {-2, 0, 0.05, 0, 0.5, 0.05, 1, -0.25, 0.1, 2, 0, 0.05};
    int n = static_cast<int>(points.size() / 3);
    MPI_Send(&n, 1, MPI_INT, 0, 0, MPI_COMM_WORLD);
    if (n > 0)
        MPI_Send(points.data(), 3 * n, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD);
    int spindles;
    MPI_Recv(&spindles, 1, MPI_INT, 0, 0, MPI_COMM_WORLD, &s);
    std::vector<double> x(3 * spindles);
    MPI_Recv(x.data(), 3 * spindles, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD, &s);
    for (int k = 0; k < steps; k++)
        MPI_Recv(x.data(), 3, MPI_DOUBLE, 0, k, MPI_COMM_WORLD, &s);
}

static void tire(int steps, double mass) {
    MPI_Status s;
    census(ChVehicleCosimBaseNode::NodeType::TIRE);
    double x[13];
    MPI_Recv(x, 3, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD, &s);
    double info[3] = {mass, 0.45, 0.25};
    MPI_Send(info, 3, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD);
    double load;
    MPI_Recv(&load, 1, MPI_DOUBLE, 0, 0, MPI_COMM_WORLD, &s);
    for (int k = 0; k < steps; k++) {
        MPI_Recv(x, 13, MPI_DOUBLE, 0, k, MPI_COMM_WORLD, &s);
        double f[6] = {200 * std::sin(0.05 * k), 60 * std::cos(0.03 * k), 9.81 * load + 40 * std::sin(0.2 * k),
                       5, -20 * std::sin(0.05 * k), 3};
        MPI_Send(f, 6, MPI_DOUBLE, 0, k, MPI_COMM_WORLD);
    }
}

static std::shared_ptr<ChVehicleCosimDBPRig> imposed_slip() {
    return chrono_types::make_shared<ChVehicleCosimDBPRigImposedSlip>(
        ChVehicleCosimDBPRigImposedSlip::ActuationType::SET_ANG_VEL, 2.0, 0.25);
}

static std::shared_ptr<ChVehicleCosimDBPRig> imposed_speed() {
    return chrono_types::make_shared<ChVehicleCosimDBPRigImposedAngVel>(3.0, 400.0);
}

static void attach(ChVehicleCosimWheeledMBSNode* node, std::shared_ptr<ChVehicleCosimDBPRig> rig) {
    rig->SetRampingIntervals(0.01, 0.02);
    rig->SetDBPFilterWindow(0.02);
    rig->SetSlipFilterWindow(0.05);
    node->AttachDrawbarPullRig(rig);
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank, size;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    MPI_Comm_size(MPI_COMM_WORLD, &size);
    const int scene = std::stoi(argv[1]);
    const int steps = scene < 4 ? 60 : 40;
    const std::string out = argv[2];
    SetChronoDataPath(std::string(argv[3]) + "/");
    SetVehicleDataPath(std::string(argv[3]) + "/vehicle/");
    trace_open(out);
    cosim::InitializeFramework(size - 2);
    if (rank == TERRAIN_NODE_RANK) {
        terrain(steps, scene != 1);
    } else if (rank > TERRAIN_NODE_RANK) {
        tire(steps, scene == 1 ? 5 : 37.6);
    } else {
        ChVehicleCosimWheeledMBSNode* node;
        if (scene < 3) {
            auto rig = new ChVehicleCosimRigNode();
            rig->SetTotalMass(scene == 1 ? 0.5 : 100);
            rig->SetToeAngle(scene == 0 ? 0.2 : scene == 1 ? -0.35 : 0);
            rig->SetInitialLocation(ChVector3d(1, 0.1, 0.425));
            node = rig;
            attach(node, scene == 0 ? imposed_slip() : imposed_speed());
        } else if (scene == 6 || scene == 7) {
            auto rover = new ChVehicleCosimCuriosityNode();
            std::shared_ptr<curiosity::CuriosityDriver> driver;
            if (scene == 6)
                driver = chrono_types::make_shared<curiosity::CuriosityDCMotorControl>();
            else
                driver = chrono_types::make_shared<curiosity::CuriositySpeedDriver>(0.02, 1.5);
            driver->SetSteering(0.1);
            rover->SetDriver(driver);
            rover->SetInitialLocation(ChVector3d(1, 0.5, 0.6));
            rover->SetInitialYaw(0.3);
            node = rover;
            if (scene == 7)
                attach(node, imposed_speed());
        } else if (scene > 3) {
            auto rover = new ChVehicleCosimViperNode();
            std::shared_ptr<viper::ViperDriver> driver;
            if (scene == 8)
                driver = chrono_types::make_shared<viper::ViperDCMotorControl>();
            else
                driver = chrono_types::make_shared<viper::ViperSpeedDriver>(0.02, 1.5);
            driver->SetSteering(0.1);
            driver->SetLifting(0.05);
            rover->SetDriver(driver);
            rover->SetInitialLocation(ChVector3d(1, 0.5, 0.6));
            rover->SetInitialYaw(0.3);
            node = rover;
            if (scene == 5)
                attach(node, imposed_slip());
        } else {
            auto car = new ChVehicleCosimWheeledVehicleNode(
                GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"),
                GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"),
                GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
            car->SetInitialLocation(ChVector3d(3, 0, 0.45));
            node = car;
        }
        node->SetChassisFixed(scene == 2 || scene == 3 || scene == 8);
        node->SetVerbose(false);
        node->SetStepSize(0.7e-3);
        node->SetOutDir(out + "_dir", "");
        node->Initialize();
        auto solver = std::dynamic_pointer_cast<ChIterativeSolver>(Query::Chassis(*node)->GetSystem()->GetSolver());
        solver->SetMaxIterations(4096);
        solver->SetTolerance(1e-14);
        FILE* f = trace_file();
        if (auto path = node->GetPath()) {
            for (int i = 0; i <= 8; i++) {
                auto p = path->Eval(i / 8.);
                std::fprintf(f, "P,%.17g,%.17g,%.17g,%.17g\n", i / 8., p.x(), p.y(), p.z());
            }
        }
        unsigned int n = Query::Count(*node);
        std::fprintf(f, "Q,%u", n);
        for (unsigned int i = 0; i < n; i++) {
            auto b = Query::Spindle(*node, i);
            std::fprintf(f, ",%.17g,%.17g,%d", Query::Load(*node, i), b->GetMass(), (int)b->IsFixed());
        }
        std::fprintf(f, ",%d\n", (int)Query::Chassis(*node)->IsFixed());
        int frame = 0;
        for (int k = 0; k < steps; k++) {
            node->Synchronize(k, k * 1e-3);
            node->Advance(1e-3);
            std::fprintf(f, "S,%d,%.17g", k + 1, Query::Chassis(*node)->GetChTime());
            for (unsigned int i = 0; i < n; i++)
                state(*Query::Spindle(*node, i));
            state(*Query::Chassis(*node));
            std::fprintf(f, "\n");
            if (scene != 3 && (k == 0 || k % 20 == 19))
                node->OutputData(frame++);
        }
    }
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/main.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChronoModels_robot -lChrono_vehicle -lChrono_core -o "$tmp/nodes"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
fields() { awk -v head="$1" '{ $1 = $1; gsub(/ /, ","); print head "," $0 }' "$2"; }
run() {
    local c=$1 ranks=$2
    (cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "${mpi[@]}" -n "$ranks" "$tmp/nodes" "$c" "$tmp/run$c" "$root/data" > "$tmp/run$c.log")
    echo "C,$c"
    cat "$tmp/run$c.0"
    [ "$c" = 3 ] && return
    local dir k
    dir=$(ls -d "$tmp/run${c}_dir"/*)
    if [ -f "$dir/settings.info" ]; then
        # Blank lines of the settings are left out.
        awk 'NF' "$dir/settings.info" > "$tmp/settings"
        fields W "$tmp/settings"
    fi
    fields R "$dir/results.dat"
    for k in 1 2 3 4; do
        for file in "$dir/data_0000$k.dat" "$dir/simulation/data_0000$k.dat"; do
            [ -f "$file" ] && fields "F,$k" "$file"
        done
    done
    if [ -s "$dir/DBP.dat" ]; then fields D "$dir/DBP.dat"; fi
}
for c in 0:3 1:3 2:3 3:6; do run "${c%:*}" "${c#*:}"; done > "$out/vehicle-cosim-rig-node.csv"
for c in 4:6 5:6 6:8 7:8 8:6; do run "${c%:*}" "${c#*:}"; done > "$out/vehicle-cosim-rover-node.csv"
