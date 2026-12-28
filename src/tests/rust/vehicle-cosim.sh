#!/usr/bin/env bash
# Usage: bash vehicle-cosim.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON and MPI found,
# so that Chrono_vehicle_cosim exists. Needs mpicxx and mpirun (Open MPI).
# Runs the real co-simulation nodes as three MPI ranks: ChVehicleCosimRigNode
# with a ChVehicleCosimDBPRigImposedSlip rig (rank 0), ChVehicleCosimTerrainNodeRigid
# or ChVehicleCosimTerrainNodeSCM (rank 1) and ChVehicleCosimTireNodeRigid (rank 2);
# a third run pairs rigid terrain with ChVehicleCosimTireNodeBypass (BODY interface);
# a fourth run adds ChVehicleCosimOtherNode as rank 3 to the rigid run;
# a fifth run of 10 steps gives the rigid tire node the MESH interface of ChVehicleCosimTireNode:
# LoadMeshState sends the vertices of the contact mesh moved with the spindle, ApplyMeshForces
# and LoadSpindleForce reduce the vertex forces to the spindle center.
# A PMPI layer records every MPI_Send, MPI_Recv and MPI_Allgather of every rank.
# Outputs, CSV without header, 17 significant digits:
#   vehicle-cosim-rigid.csv, vehicle-cosim-scm.csv, vehicle-cosim-bypass.csv, vehicle-cosim-other.csv,
#   vehicle-cosim-mesh.csv, one line per event:
#     M,rank,seq,op,peer,tag,datatype,count,values...   op 0 send, 1 recv, 2 allgather
#       (datatype 0 int, 1 float, 2 double, 3 char; allgather: own value then all values)
#     D,step,time,location,lin_vel,ang_vel,slip,filtered_slip,dbp,filtered_dbp   (rank 0 after Advance)
#   vehicle-cosim-tire-output.csv: the files that the tire node of the rigid run writes in
#     OutputData(0) after the last step, one row per line, the space-separated tokens as printed:
#     E,tokens  results.dat    I,tokens  mesh_info.dat
#     V,tokens  simulation/mesh_state_00001.dat    L,tokens  simulation/terrain_force_00001.dat
#   vehicle-cosim-dbp-corrected.csv: drawbar rig regression (vehicle-cosim-dbp.sh).
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle_cosim}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

cat >"$tmp/rig.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono/core/ChTypes.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimRigNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeRigid.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeBypass.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeRigid.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeSCM.h"
#include "chrono_vehicle/cosim/ChVehicleCosimOtherNode.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();
FILE* trace_file();

// The rigid tire with the MESH interface.
class MeshTire : public ChVehicleCosimTireNodeRigid {
  public:
    using ChVehicleCosimTireNodeRigid::ChVehicleCosimTireNodeRigid;

  private:
    virtual InterfaceType GetInterfaceType() const override { return InterfaceType::MESH; }
    virtual void LoadMeshState(MeshState& s) override {
        for (const auto& v : m_geometry.coll_meshes[0].trimesh->GetCoordsVertices()) {
            s.vpos.push_back(m_spindle->TransformPointLocalToParent(v));
            s.vvel.push_back(m_spindle->PointSpeedLocalToParent(v));
        }
    }
    virtual void ApplyMeshForces(const MeshContact& c) override {
        m_sum = TerrainForce();
        m_sum.point = m_spindle->GetPos();
        const auto& v = m_geometry.coll_meshes[0].trimesh->GetCoordsVertices();
        for (int i = 0; i < c.nv; i++) {
            m_sum.force += c.vforce[i];
            m_sum.moment += Vcross(m_spindle->TransformPointLocalToParent(v[c.vidx[i]]) - m_sum.point, c.vforce[i]);
        }
    }
    virtual void LoadSpindleForce(TerrainForce& f) override { f = m_sum; }
    TerrainForce m_sum;
};

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    std::string terrain_kind = argv[1];
    int steps = std::stoi(argv[2]);
    std::string out = argv[3];
    SetChronoDataPath(std::string(argv[4]) + "/");
    SetVehicleDataPath(std::string(argv[4]) + "/vehicle/");
    bool bypass = argc > 5 && std::string(argv[5]) == "bypass";
    bool mesh = argc > 5 && std::string(argv[5]) == "mesh";
    trace_open(out);
    cosim::InitializeFramework(1);
    const double step = 1e-3;
    ChVehicleCosimBaseNode* node = nullptr;
    std::shared_ptr<ChVehicleCosimDBPRig> rig;
    std::shared_ptr<ChVehicleCosimRigNode> keep;
    if (rank > TIRE_NODE_RANK(0)) {
        node = new ChVehicleCosimOtherNode();
    } else if (rank == MBS_NODE_RANK) {
        auto r = chrono_types::make_shared<ChVehicleCosimDBPRigImposedSlip>(
            ChVehicleCosimDBPRigImposedSlip::ActuationType::SET_ANG_VEL, 2.0, 0.25);
        r->SetDBPFilterWindow(0.02);
        r->SetSlipFilterWindow(0.05);
        r->SetRampingIntervals(0.05, 0.1);
        rig = r;
        auto mbs = new ChVehicleCosimRigNode();
        mbs->SetVerbose(false);
        mbs->SetInitialLocation(ChVector3d(1, 0, std::string(argv[5]) == "mesh" ? 0.4 : 0.425));  // several vertices of the mesh in contact
        mbs->SetStepSize(step);
        mbs->SetTotalMass(100);
        mbs->SetOutDir(out + "_dir", "");
        mbs->AttachDrawbarPullRig(rig);
        node = mbs;
    } else if (rank == TIRE_NODE_RANK(0) && bypass) {
        auto tire = new ChVehicleCosimTireNodeBypass(0, 37.6, 0.4699, 0.254);
        tire->SetVerbose(false);
        tire->SetStepSize(step);
        tire->SetOutDir(out + "_dir", "");
        node = tire;
    } else if (rank == TIRE_NODE_RANK(0)) {
        auto file = GetVehicleDataFile("cosim/tire/RigidTire_mesh_coarse.json");
        auto tire = mesh ? new MeshTire(0, file) : new ChVehicleCosimTireNodeRigid(0, file);
        tire->SetVerbose(false);
        tire->SetStepSize(step);
        tire->SetOutDir(out + "_dir", "");
        node = tire;
    } else if (rank == TERRAIN_NODE_RANK) {
        if (terrain_kind == "rigid") {
            auto t = new ChVehicleCosimTerrainNodeRigid(GetVehicleDataFile("cosim/terrain/rigid.json"), ChContactMethod::SMC);
            t->SetDimensions(6, 2);
            t->SetVerbose(false);
            t->SetStepSize(step);
            t->SetOutDir(out + "_dir", "");
            node = t;
        } else {
            auto t = new ChVehicleCosimTerrainNodeSCM(GetVehicleDataFile("cosim/terrain/scm_soft.json"));
            t->SetDimensions(6, 2);
            t->SetVerbose(false);
            t->SetStepSize(step);
            t->SetNumThreads(1);
            t->SetOutDir(out + "_dir", "");
            node = t;
        }
    }
    node->Initialize();
    for (int is = 0; is < steps; is++) {
        double time = is * step;
        node->Synchronize(is, time);
        node->Advance(step);
        if (rank == MBS_NODE_RANK) {
            std::fprintf(trace_file(), "D,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", is, time + step,
                         rig->GetLocation(), rig->GetLinVel(), rig->GetAngVel(), rig->GetSlip(), rig->GetFilteredSlip(),
                         rig->GetDBP(), rig->GetFilteredDBP());
        }
    }
    if (rank == TIRE_NODE_RANK(0) && !bypass)
        node->OutputData(0);
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP

bash "$(dirname "$0")/vehicle-cosim-dbp.sh" "$build" "$out"

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" -rdynamic "$tmp/rig.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_core -o "$tmp/rig"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
for run in rigid:rigid:3:300 scm:rigid:3:300 bypass:bypass:3:300 other:rigid:4:300 mesh:mesh:3:10; do
    IFS=: read -r name tire ranks steps <<<"$run"
    kind=$name
    [ "$name" = scm ] || kind=rigid
    (cd "$tmp" && OMPI_MCA_btl=self,vader "${mpi[@]}" -n "$ranks" "$tmp/rig" "$kind" "$steps" "$tmp/$name" "$root/data" "$tire" > "$tmp/$name.log")
    for ((r = 0; r < ranks; r++)); do cat "$tmp/$name.$r"; done > "$out/vehicle-cosim-$name.csv"
done
fields() { awk -v head="$1" '{ $1 = $1; gsub(/ /, ","); print head "," $0 }' "$2"; }
dir=$(ls -d "$tmp"/rigid_dir/TIRE*)
{
    fields E "$dir/results.dat"
    fields I "$dir/mesh_info.dat"
    fields V "$dir/simulation/mesh_state_00001.dat"
    fields L "$dir/simulation/terrain_force_00001.dat"
} > "$out/vehicle-cosim-tire-output.csv"
