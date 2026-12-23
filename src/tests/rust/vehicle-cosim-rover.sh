#!/usr/bin/env bash
# Usage: bash vehicle-cosim-rover.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON,
# CH_ENABLE_MODULE_ROBOT_MODELS=ON and MPI found (Chrono_vehicle_cosim with the
# rover nodes). Needs mpicxx and mpirun (Open MPI). Runs one exchange of the real
# ChVehicleCosimViperNode and ChVehicleCosimCuriosityNode (rank 0, speed driver,
# initial location (1, 0.5, 0.6) m above the terrain, yaw 0.3 rad) with
# ChVehicleCosimTerrainNodeRigid from rigid.json (rank 1, 6 x 2 m) and one
# ChVehicleCosimTireNodeBypass per wheel (ranks 2 and up: 10 kg, 0.25 m, 0.2 m),
# and records every MPI call with vehicle-cosim-pmpi.h: the initialization, the
# synchronization of step 0 and the advance of 1 ms.
# Outputs vehicle-cosim-viper.csv and vehicle-cosim-curiosity.csv, CSV without
# header, the M rows of vehicle-cosim.sh (17 significant digits).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-rover.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

cat >"$tmp/rover.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono/core/ChTypes.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimViperNode.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimCuriosityNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeBypass.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    std::string rover = argv[1];
    std::string out = argv[2];
    SetChronoDataPath(std::string(argv[3]) + "/");
    SetVehicleDataPath(std::string(argv[3]) + "/vehicle/");
    trace_open(out);
    cosim::InitializeFramework(1);
    const double step = 1e-3;
    ChVehicleCosimBaseNode* node = nullptr;
    if (rank == MBS_NODE_RANK) {
        if (rover == "viper") {
            auto n = new ChVehicleCosimViperNode();
            n->SetDriver(chrono_types::make_shared<viper::ViperSpeedDriver>(1.0, 1.0));
            n->SetInitialLocation(ChVector3d(1, 0.5, 0.6));
            n->SetInitialYaw(0.3);
            node = n;
        } else {
            auto n = new ChVehicleCosimCuriosityNode();
            n->SetDriver(chrono_types::make_shared<curiosity::CuriositySpeedDriver>(1.0, 1.0));
            n->SetInitialLocation(ChVector3d(1, 0.5, 0.6));
            n->SetInitialYaw(0.3);
            node = n;
        }
        auto mbs = static_cast<ChVehicleCosimWheeledMBSNode*>(node);
        mbs->SetVerbose(false);
        mbs->SetStepSize(step);
        mbs->SetOutDir(out + "_dir", "");
    } else if (rank == TERRAIN_NODE_RANK) {
        auto t = new ChVehicleCosimTerrainNodeRigid(GetVehicleDataFile("cosim/terrain/rigid.json"), ChContactMethod::SMC);
        t->SetDimensions(6, 2);
        t->SetVerbose(false);
        t->SetStepSize(step);
        t->SetOutDir(out + "_dir", "");
        node = t;
    } else {
        auto tire = new ChVehicleCosimTireNodeBypass(rank - TIRE_NODE_RANK(0), 10, 0.25, 0.2);
        tire->SetVerbose(false);
        tire->SetStepSize(step);
        tire->SetOutDir(out + "_dir", "");
        node = tire;
    }
    node->Initialize();
    node->Synchronize(0, 0);
    node->Advance(step);
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/rover.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChronoModels_robot -lChrono_vehicle -lChrono_core -o "$tmp/rover"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
for run in viper:6 curiosity:8; do
    IFS=: read -r name ranks <<<"$run"
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n "$ranks" "$tmp/rover" "$name" "$tmp/$name" "$root/data" > "$tmp/$name.log")
    for ((r = 0; r < ranks; r++)); do cat "$tmp/$name.$r"; done > "$out/vehicle-cosim-$name.csv"
done
