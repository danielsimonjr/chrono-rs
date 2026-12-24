#!/usr/bin/env bash
# Usage: bash vehicle-cosim-tracked.sh BUILD OUT
# BUILD is a shared, double precision Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and
# CH_ENABLE_MODULE_VEHICLE_COSIM=ON, MPI found (Chrono_vehicle_cosim). Runs the real
# co-simulation nodes as two MPI ranks, as vehicle-cosim.sh does:
# ChVehicleCosimTrackedVehicleNode with the M113 single-pin vehicle and its shafts
# powertrain from data/vehicle/M113 (rank 0, no driver: throttle 0.5), initial location
# (-5, 0, 0.5) and yaw 0, and ChVehicleCosimTerrainNodeRigid of
# data/vehicle/cosim/terrain/rigid.json, 20 m x 5 m (rank 1), 3 steps of 1 ms.
# The M113 sprocket, idler wheel and chassis files name their meshes "vehicle/M113/meshes/..."
# for GetVehicleDataFile, which prefixes the vehicle data path (data/vehicle/): the node
# loads these meshes (MESH visualization) and aborts. The run uses a vehicle data path of
# links to the entries of data/vehicle plus a link "vehicle" to data/vehicle itself.
# Output vehicle-cosim-tracked.csv: the M rows of vehicle-cosim.sh (PMPI record of each
# rank): the census, the shoe geometry, mass and counts, then the states of all shoes and
# the forces on them at each step; then the output of rank 0 after Initialize (OutputData(0)):
#   B,time,GetPos x,y,z of the vehicle (17 significant digits)
#   R,the time and position tokens of the line of results.dat (its solver timers, wall-clock
#     times, dropped)
#   F,the tokens of each line of the frame file simulation/data_00001.dat
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-tracked.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/tracked.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.h"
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
    int steps = std::stoi(argv[1]);
    std::string out = argv[2];
    SetChronoDataPath(std::string(argv[3]) + "/");
    SetVehicleDataPath(std::string(argv[4]) + "/");
    trace_open(out);
    cosim::InitializeFramework(0);
    const double step = 1e-3;
    ChVehicleCosimBaseNode* node = nullptr;
    if (rank == MBS_NODE_RANK) {
        auto vehicle = new ChVehicleCosimTrackedVehicleNode(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"),
                                                       GetVehicleDataFile("M113/powertrain/M113_EngineShafts.json"),
                                                       GetVehicleDataFile("M113/powertrain/M113_AutomaticTransmissionShafts.json"));
        vehicle->SetVerbose(false);
        vehicle->SetInitialLocation(ChVector3d(-5, 0, 0.5));
        vehicle->SetInitialYaw(0);
        vehicle->SetStepSize(step);
        vehicle->SetOutDir(out + "_dir", "");
        node = vehicle;
    } else {
        auto terrain = new ChVehicleCosimTerrainNodeRigid(GetVehicleDataFile("cosim/terrain/rigid.json"), ChContactMethod::SMC);
        terrain->SetDimensions(20, 5);
        terrain->SetVerbose(false);
        terrain->SetStepSize(step);
        terrain->SetOutDir(out + "_dir", "");
        node = terrain;
    }
    node->Initialize();
    if (rank == MBS_NODE_RANK) {
        auto vehicle = static_cast<ChVehicleCosimTrackedVehicleNode*>(node);
        vehicle->OutputData(0);
        const auto& p = vehicle->GetVehicle()->GetPos();
        std::fprintf(trace_file(), "B,%.17g,%.17g,%.17g,%.17g\n", vehicle->GetVehicle()->GetChTime(), p.x(), p.y(), p.z());
    }
    for (int is = 0; is < steps; is++) {
        double time = is * step;
        node->Synchronize(is, time);
        node->Advance(step);
    }
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP
cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"
mkdir "$tmp/vdata"
for e in "$root/data/vehicle"/*; do ln -s "$e" "$tmp/vdata/"; done
ln -s "$root/data/vehicle" "$tmp/vdata/vehicle"
flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/tracked.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/tracked"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
(cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n 2 "$tmp/tracked" 3 "$tmp/run" "$root/data" "$tmp/vdata" > "$tmp/run.log")
{
    grep '^M,' "$tmp/run.0"
    cat "$tmp/run.1"
    grep '^B,' "$tmp/run.0"
    awk '{ print "R," $1 "," $2 "," $3 "," $4 }' "$tmp/run_dir/MBS/results.dat"
    awk '{ $1 = $1; gsub(/ /, ","); print "F," $0 }' "$tmp/run_dir/MBS/simulation/data_00001.dat"
} >"$out/vehicle-cosim-tracked.csv"
