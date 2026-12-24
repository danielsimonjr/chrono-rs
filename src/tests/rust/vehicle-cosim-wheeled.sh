#!/usr/bin/env bash
# Usage: bash vehicle-cosim-wheeled.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found, so that Chrono_vehicle_cosim exists.
# Needs mpicxx and mpirun (Open MPI).
# Runs the real co-simulation nodes as six MPI ranks: ChVehicleCosimWheeledVehicleNode with the JSON HMMWV
# (HMMWV_Vehicle_4WD.json, HMMWV_EngineShafts.json, HMMWV_AutomaticTransmissionShafts.json) on rank 0,
# ChVehicleCosimTerrainNodeRigid (cosim/terrain/rigid.json with a Young modulus of 2e7 Pa in place of 8e5 Pa, so
# that the tires sink a few millimeters, SMC, patch 20 m x 6 m) on rank 1 and four
# ChVehicleCosimTireNodeBypass (37.6 kg, radius 0.4699 m, width 0.254 m) on ranks 2 to 5, 300 steps of 1 ms. The
# vehicle starts at (3, 0, 0.45) m (the patch spans x from 0 to 20 m) above the terrain height with a yaw of 0.3 rad. Five cases:
#   0 no driver (throttle 0.5);
#   1 SetDriver with a ChDataDriver (steering of both signs, throttle, braking and clutch, see below);
#   2 a ChVehicleCosimDBPRigImposedSlip, SET_ANG_VEL 6 rad/s, slip 0.2;
#   3 a ChVehicleCosimDBPRigImposedSlip, SET_LIN_VEL 2 m/s, slip -0.1;
#   4 a ChVehicleCosimDBPRigImposedAngVel, 4 rad/s, force rate 4000 N/s.
#   The rigs have the filter windows 0.02 s (drawbar pull) and 0.05 s (slip) and the ramping intervals 0.05 s and
#   0.1 s, so the axle speed command is zero up to 0.05 s.
# A PMPI layer (vehicle-cosim-pmpi.h) records every MPI call of rank 0. Output vehicle-cosim-wheeled.csv, CSV without
# header, 17 significant digits, the rows of each case after its row
#   C,case
#   M,rank,seq,op,peer,tag,datatype,count,values...   (rank 0; op 0 send, 1 recv, 2 allgather; every receive, and
#                                                      the sends of the initialization and of every tenth step)
#   D,step,time,location,lin_vel,ang_vel,slip,filtered_slip,dbp,filtered_dbp   (rig cases, every tenth step)
#   S,step,time after the step, chassis reference position xyz, rotation e0..e3, GetSpeed, then per spindle (front
#     left, front right, rear left, rear right) z, x velocity and GetSpindleOmega, then gear, engine motor speed and
#     powertrain output torque   (every tenth step)
#   H,total mass (GetMass after the tires), then the mass and Iyy of each spindle   (after Initialize)
#   B,frame,time,GetRefFrame position xyz and rotation e0..e3, then for the chassis and each spindle position,
#     rotation, GetPosDt and GetRotDt   (OutputData at steps 150 and 300)
#   R,values of a line of results.dat, without the solver timer line of each frame (wall-clock times)
#   F,frame,values of a line of the frame file simulation/data_0000{frame}.dat
#   P,values of a line of DBP.dat   (rig cases)
#   The values of R, F and P rows are the tokens of the files as written (two spaces between them in results.dat
#   and DBP.dat, a space in the frame files, and a trailing delimiter in the frame files and DBP.dat).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-wheeled.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

cat >"$tmp/main.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include <vector>
#include "chrono/core/ChTypes.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChDataDriver.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimWheeledVehicleNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeBypass.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();
FILE* trace_file();

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    int which = std::stoi(argv[1]);
    int steps = std::stoi(argv[2]);
    std::string out = argv[3];
    SetChronoDataPath(std::string(argv[4]) + "/");
    SetVehicleDataPath(std::string(argv[4]) + "/vehicle/");
    trace_open(out);
    cosim::InitializeFramework(4);
    const double step = 1e-3;
    ChVehicleCosimBaseNode* node = nullptr;
    ChVehicleCosimWheeledVehicleNode* vnode = nullptr;
    std::shared_ptr<ChVehicleCosimDBPRig> rig;
    if (rank == MBS_NODE_RANK) {
        vnode = new ChVehicleCosimWheeledVehicleNode(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"),
                                                     GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"),
                                                     GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
        vnode->SetVerbose(false);
        vnode->SetInitialLocation(ChVector3d(3, 0, 0.45));
        vnode->SetInitialYaw(0.3);
        vnode->SetStepSize(step);
        vnode->SetOutDir(out + "_dir", "");
        using A = ChVehicleCosimDBPRigImposedSlip::ActuationType;
        if (which == 1) {
            std::vector<ChDataDriver::Entry> data = {
                {0.0, 0.0, 0.0, 0.0, 0.0},  {0.05, 0.4, 0.9, 0.0, 0.0}, {0.12, -0.6, 0.3, 0.0, 0.5},
                {0.2, -0.2, 0.0, 0.7, 0.0}, {0.26, 0.3, 0.6, 0.1, 0.0}};
            vnode->SetDriver(chrono_types::make_shared<ChDataDriver>(*vnode->GetVehicle(), data));
        } else if (which == 2) {
            rig = chrono_types::make_shared<ChVehicleCosimDBPRigImposedSlip>(A::SET_ANG_VEL, 6.0, 0.2);
        } else if (which == 3) {
            rig = chrono_types::make_shared<ChVehicleCosimDBPRigImposedSlip>(A::SET_LIN_VEL, 2.0, -0.1);
        } else if (which == 4) {
            rig = chrono_types::make_shared<ChVehicleCosimDBPRigImposedAngVel>(4.0, 4000.0);
        }
        if (rig) {
            rig->SetDBPFilterWindow(0.02);
            rig->SetSlipFilterWindow(0.05);
            rig->SetRampingIntervals(0.05, 0.1);
            vnode->AttachDrawbarPullRig(rig);
        }
        node = vnode;
    } else if (rank == TERRAIN_NODE_RANK) {
        auto t = new ChVehicleCosimTerrainNodeRigid(argv[5], ChContactMethod::SMC);
        t->SetDimensions(20, 6);
        t->SetVerbose(false);
        t->SetStepSize(step);
        t->SetOutDir(out + "_dir", "");
        node = t;
    } else {
        auto tire = new ChVehicleCosimTireNodeBypass(rank - TIRE_NODE_RANK(0), 37.6, 0.4699, 0.254);
        tire->SetVerbose(false);
        tire->SetStepSize(step);
        tire->SetOutDir(out + "_dir", "");
        node = tire;
    }
    node->Initialize();
    std::shared_ptr<ChWheeledVehicle> vehicle;
    std::vector<std::shared_ptr<ChBody>> spindles;
    if (vnode) {
        vehicle = vnode->GetVehicle();
        // GetSpindleBody(i) is private: the wheel i / 2 on the left for even i, as the node maps it.
        for (int i = 0; i < 4; i++)
            spindles.push_back(vehicle->GetWheel(i / 2, i % 2 == 0 ? LEFT : RIGHT)->GetSpindle());
        std::fprintf(trace_file(), "H,%.17g", vehicle->GetMass());
        for (auto& s : spindles)
            std::fprintf(trace_file(), ",%.17g,%.17g", s->GetMass(), s->GetInertiaXX().y());
        std::fprintf(trace_file(), "\n");
    }
    int frame = 0;
    for (int is = 0; is < steps; is++) {
        double time = is * step;
        node->Synchronize(is, time);
        node->Advance(step);
        if (!vnode || (is + 1) % 10)
            continue;
        if (rig) {
            std::fprintf(trace_file(), "D,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", is, time + step,
                         rig->GetLocation(), rig->GetLinVel(), rig->GetAngVel(), rig->GetSlip(), rig->GetFilteredSlip(),
                         rig->GetDBP(), rig->GetFilteredDBP());
        }
        const auto& ref = vehicle->GetChassisBody()->GetFrameRefToAbs();
        std::fprintf(trace_file(), "S,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", is + 1,
                     vehicle->GetChTime(), ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(),
                     ref.GetRot().e1(), ref.GetRot().e2(), ref.GetRot().e3(), vehicle->GetSpeed());
        for (int i = 0; i < 4; i++)
            std::fprintf(trace_file(), ",%.17g,%.17g,%.17g", spindles[i]->GetPos().z(), spindles[i]->GetPosDt().x(),
                         vehicle->GetSpindleOmega(i / 2, i % 2 == 0 ? LEFT : RIGHT));
        auto pt = vehicle->GetPowertrainAssembly();
        std::fprintf(trace_file(), ",%d,%.17g,%.17g\n", pt->GetTransmission()->GetCurrentGear(),
                     pt->GetEngine()->GetMotorSpeed(), pt->GetOutputTorque());
        if ((is + 1) % 150 == 0) {
            vnode->OutputData(frame);
            const auto& rf = vehicle->GetRefFrame();
            std::fprintf(trace_file(), "B,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", frame, vehicle->GetChTime(),
                         rf.GetPos().x(), rf.GetPos().y(), rf.GetPos().z(), rf.GetRot().e0(), rf.GetRot().e1(),
                         rf.GetRot().e2(), rf.GetRot().e3());
            std::vector<std::shared_ptr<ChBody>> bodies = {vehicle->GetChassisBody()};
            bodies.insert(bodies.end(), spindles.begin(), spindles.end());
            for (auto& b : bodies) {
                const auto &p = b->GetPos(), &v = b->GetPosDt();
                const auto &q = b->GetRot(), &d = b->GetRotDt();
                std::fprintf(trace_file(), ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                             p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), d.e0(), d.e1(),
                             d.e2(), d.e3());
            }
            std::fprintf(trace_file(), "\n");
            frame++;
        }
    }
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/main.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/cosim"
sed 's/"Young modulus": 8e5/"Young modulus": 2e7/' "$root/data/vehicle/cosim/terrain/rigid.json" >"$tmp/rigid.json"
grep -q '"Young modulus": 2e7' "$tmp/rigid.json"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
: >"$out/vehicle-cosim-wheeled.csv"
for c in 0 1 2 3 4; do
    (cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "${mpi[@]}" -n 6 "$tmp/cosim" "$c" 300 "$tmp/run$c" "$root/data" "$tmp/rigid.json" > "$tmp/run$c.log")
    # Rank 0 only; the sends of the steps between every tenth one are dropped (field 6 is the tag, the step number).
    { echo "C,$c"; awk -F, '$1 != "M" || $4 != 0 || $6 % 10 == 0' "$tmp/run$c.0"; } >>"$out/vehicle-cosim-wheeled.csv"
    # The output files of the vehicle node: seven lines per frame in results.dat, the last one the solver timers.
    d="$tmp/run${c}_dir/MBS"
    {
        awk 'NR % 7 != 0 { $1 = $1; gsub(/ /, ","); print "R," $0 }' "$d/results.dat"
        for f in "$d"/simulation/data_*.dat; do
            n=${f##*_}
            n=${n%.dat}
            awk -v n=$((10#$n)) '{ $1 = $1; gsub(/ /, ","); print "F," n "," $0 }' "$f"
        done
        if [ -f "$d/DBP.dat" ]; then awk '{ $1 = $1; gsub(/ /, ","); print "P," $0 }' "$d/DBP.dat"; fi
    } >>"$out/vehicle-cosim-wheeled.csv"
done
