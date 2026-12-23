#!/usr/bin/env bash
# Usage: bash vehicle-cosim-granular-omp.sh BUILD OUT
# BUILD is a shared, double precision Chrono build with CH_ENABLE_MODULE_VEHICLE=ON,
# CH_ENABLE_MODULE_VEHICLE_COSIM=ON, CH_ENABLE_MODULE_MULTICORE=ON (Thrust, OpenMP) and
# MPI found, so that Chrono_vehicle_cosim holds ChVehicleCosimTerrainNodeGranularOMP.
# Builds the real node from inline specification files (SMC), lets Settle run one step
# (SetSettlingTime of one step), then steps its ChSystemMulticoreSMC 49 more times
# through GetSystem(), on one OpenMP thread. Output vehicle-cosim-granular-omp.csv,
# CSV without header, 17 significant digits:
#   J,case,hex   the bytes of the specification file of the case, in hex
#   C,case,step_size,num_particles,init_height,packing_density,depth   after Settle
#   S,case,step,time,contacts,kinetic_energy,max_z,Fx,Fy,Fz,Tx,Ty,Tz   after each step;
#     kinetic energy as CalcTotalKineticEnergy (bodies with tag > 0), force and torque
#     GetContactForce and GetContactTorque of the container (body 0)
#   B,case,step,index,tag,x,y,z,e0,e1,e2,e3,vx,vy,vz,wx,wy,wz   every body at steps 1, 2,
#     10, 25 and 50; w is the angular velocity in the body frame
#   O,case,x,y,z,vx,vy,vz                    the lines of simulation/simulation_00001.dat
#   K,case,time / K,case,n / K,case,tag,...   the lines of the checkpoint file, both written
#     by the node after step 50 (OutputData(0), WriteCheckpoint); the fields are the
#     space-separated tokens of the line, as printed
#   N,1,frame,x,y,z,vx,vy,vz   the lines of settling/settling_<frame>.dat of a second node
#     of case 1 settled for 25 steps with EnableSettlingOutput(true, 200)
#   I,1,line,value   the value of each line of its settling_stats.info (Output? as 0 or 1)
#     without the last one, a wall-clock time
# A second program runs the real co-simulation nodes as three MPI ranks, as
# vehicle-cosim.sh does: ChVehicleCosimRigNode with a ChVehicleCosimDBPRigImposedSlip
# rig (rank 0), the granular node of case 4 settled for 0.02 s before Initialize
# (rank 1) and ChVehicleCosimTireNodeRigid (rank 2), 150 steps of 1 ms with a terrain
# step of 0.1 ms. Output vehicle-cosim-granular-rig.csv: the J row of case 4, then the
# M and D rows of vehicle-cosim.sh (PMPI record of every rank, rig state after each step).
# Both programs run again with ChContactMethod::NSC (ChSystemMulticoreNSC, sliding APGD): the
# bed of cases 0 and 1 into vehicle-cosim-granular-nsc.csv (rows J, C, S, B, O, K, with the
# container force after CalculateContactForces) and 70 steps of the rig, with a terrain step
# of 1 ms, into vehicle-cosim-granular-nsc-rig.csv.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-granular-omp.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/settle.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono_multicore/physics/ChSystemMulticore.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.h"
using namespace chrono;
using namespace chrono::vehicle;

static double kinetic(ChSystem* sys) {
    double ke = 0;
    for (const auto& body : sys->GetBodies()) {
        if (body->GetTag() > 0) {
            auto omg = body->GetAngVelParent();
            auto J = body->GetInertiaXX();
            ke += body->GetMass() * body->GetPosDt().Length2() + omg.Dot(J * omg);
        }
    }
    return 0.5 * ke;
}

static void step_rows(int c, int step, ChSystem* sys) {
    // The NSC system computes the body forces on request; the SMC system during the step.
    if (sys->GetContactMethod() == ChContactMethod::NSC)
        static_cast<ChSystemMulticore*>(sys)->CalculateContactForces();
    double zmax = -1e300;
    for (const auto& b : sys->GetBodies())
        if (b->GetTag() > 0 && b->GetPos().z() > zmax)
            zmax = b->GetPos().z();
    auto container = sys->GetBodies()[0];
    auto f = container->GetContactForce();
    auto t = container->GetContactTorque();
    std::printf("S,%d,%d,%.17g,%u,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", c, step, sys->GetChTime(),
                sys->GetNumContacts(), kinetic(sys), zmax, f.x(), f.y(), f.z(), t.x(), t.y(), t.z());
    if (step == 1 || step == 2 || step == 10 || step == 25 || step == 50) {
        int i = 0;
        for (const auto& b : sys->GetBodies()) {
            auto p = b->GetPos();
            auto q = b->GetRot();
            auto v = b->GetPosDt();
            auto w = b->GetAngVelLocal();
            std::printf("B,%d,%d,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", c,
                        step, i++, b->GetTag(), p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(),
                        w.x(), w.y(), w.z());
        }
    }
}

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    // Arguments: output directory, contact method, then (spec file, step size) pairs.
    std::string dir = argv[1];
    const bool nsc = std::string(argv[2]) == "NSC";
    const auto method = nsc ? ChContactMethod::NSC : ChContactMethod::SMC;
    for (int i = 3, c = 0; i + 1 < argc; i += 2, c++) {
        double h = std::stod(argv[i + 1]);
        ChVehicleCosimTerrainNodeGranularOMP node(method, argv[i]);
        node.SetVerbose(false);
        node.SetNumThreads(1);
        node.SetStepSize(h);
        node.SetOutDir(dir, std::to_string(c));
        node.SetSettlingTime(h);
        node.Settle();
        auto sys = node.GetSystem();
        double depth;
        double eta = node.CalculatePackingDensity(depth);
        int n = 0;
        for (const auto& b : sys->GetBodies())
            n += b->GetTag() >= 200;
        std::printf("C,%d,%.17g,%d,%.17g,%.17g,%.17g\n", c, h, n, node.GetInitHeight(), eta, depth);
        step_rows(c, 1, sys);
        for (int s = 2; s <= 50; s++) {
            sys->DoStepDynamics(h);
            step_rows(c, s, sys);
        }
        node.OutputData(0);
        node.WriteCheckpoint("checkpoint.dat");
        if (c == 1 && !nsc) {
            ChVehicleCosimTerrainNodeGranularOMP settled(ChContactMethod::SMC, argv[i]);
            settled.SetVerbose(false);
            settled.SetNumThreads(1);
            settled.SetStepSize(h);
            settled.SetOutDir(dir, "settled");
            settled.SetSettlingTime(25 * h);
            settled.EnableSettlingOutput(true, 200);
            settled.Settle();
        }
    }
    MPI_Finalize();
    return 0;
}
CPP

cat >"$tmp/rig.cpp" <<'CPP'
#include <mpi.h>
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimRigNode.h"
#include "chrono_vehicle/cosim/tire/ChVehicleCosimTireNodeRigid.h"
#include "chrono_vehicle/cosim/terrain/ChVehicleCosimTerrainNodeGranularOMP.h"
using namespace chrono;
using namespace chrono::vehicle;
void trace_open(const std::string& path);
void trace_close();
FILE* trace_file();

int main(int argc, char** argv) {
    MPI_Init(&argc, &argv);
    int rank;
    MPI_Comm_rank(MPI_COMM_WORLD, &rank);
    std::string spec = argv[1];
    int steps = std::stoi(argv[2]);
    std::string out = argv[3];
    const auto method = std::string(argv[5]) == "NSC" ? ChContactMethod::NSC : ChContactMethod::SMC;
    SetChronoDataPath(std::string(argv[4]) + "/");
    SetVehicleDataPath(std::string(argv[4]) + "/vehicle/");
    trace_open(out);
    cosim::InitializeFramework(1);
    const double step = 1e-3;
    ChVehicleCosimBaseNode* node = nullptr;
    std::shared_ptr<ChVehicleCosimDBPRig> rig;
    if (rank == MBS_NODE_RANK) {
        auto r = chrono_types::make_shared<ChVehicleCosimDBPRigImposedSlip>(
            ChVehicleCosimDBPRigImposedSlip::ActuationType::SET_ANG_VEL, 2.0, 0.25);
        r->SetDBPFilterWindow(0.02);
        r->SetSlipFilterWindow(0.05);
        r->SetRampingIntervals(0.05, 0.1);
        rig = r;
        auto mbs = new ChVehicleCosimRigNode();
        mbs->SetVerbose(false);
        mbs->SetInitialLocation(ChVector3d(1, 0, 0.425));
        mbs->SetStepSize(step);
        mbs->SetTotalMass(100);
        mbs->SetOutDir(out + "_dir", "");
        mbs->AttachDrawbarPullRig(rig);
        node = mbs;
    } else if (rank == TIRE_NODE_RANK(0)) {
        auto tire = new ChVehicleCosimTireNodeRigid(0, GetVehicleDataFile("cosim/tire/RigidTire_mesh_coarse.json"));
        tire->SetVerbose(false);
        tire->SetStepSize(step);
        tire->SetOutDir(out + "_dir", "");
        node = tire;
    } else {
        auto t = new ChVehicleCosimTerrainNodeGranularOMP(method, spec);
        t->SetVerbose(false);
        t->SetNumThreads(1);
        // The complementarity solver takes the step of the exchange.
        t->SetStepSize(method == ChContactMethod::NSC ? step : 1e-4);
        t->SetOutDir(out + "_dir", "");
        t->SetSettlingTime(0.02);
        t->Settle();
        node = t;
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
    trace_close();
    MPI_Finalize();
    return 0;
}
CPP
cp "$(dirname "$0")/vehicle-cosim-pmpi.h" "$tmp/pmpi.cpp"

spec() {  # sampling, layers, normal model, tangential model, material properties, cohesion, length, width, height
    cat <<JSON
{
    "Type": "GRANULAR_OMP",
    "Patch dimensions": { "Length": $7, "Width": $8 },
    "Granular material": { "Radius": 0.02, "Density": 2000 },
    "Material properties": {
        "Coefficient of friction": 0.9, "Coefficient of restitution": 0.1, "Young modulus": 8e5, "Poisson ratio": 0.3,
        "Cohesion pressure": $6, "Kn": 1e5, "Gn": 1e2, "Kt": 1e5, "Gt": 1e2
    },
    "Particle generation": { "Sampling method": "$1", "Separation factor": 1.001, "Initial height": $9, "Initialize in layers": $2 },
    "Simulation settings": {
        "Normal contact model": "$3", "Tangential displacement model": "$4", "Use material properties": $5,
        "Proxy contact radius": 0.002, "Fix proxies": true
    }
}
JSON
}
spec HCP_PACK false Hertz MultiStep true 20 0.4 0.2 0.12 >"$tmp/c0.json"
spec REGULAR_GRID true Hooke OneStep false 20 0.36 0.16 0.1 >"$tmp/c1.json"
spec HCP_PACK true Flores None true 0 0.3 0.2 0.1 >"$tmp/c2.json"
spec REGULAR_GRID false PlainCoulomb MultiStep true 5 0.3 0.14 0.12 >"$tmp/c3.json"
spec HCP_PACK false Hertz MultiStep true 20 2.0 0.6 0.12 | sed 's/"Radius": 0.02/"Radius": 0.04/' >"$tmp/c4.json"

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       "${thrust_flags[@]}" -DTHRUST_DEVICE_SYSTEM=THRUST_DEVICE_SYSTEM_OMP -DTHRUST_HOST_SYSTEM=THRUST_HOST_SYSTEM_OMP -fopenmp
       -L"$build/lib" -Wl,-rpath,"$build/lib")
mpicxx "${flags[@]}" "$tmp/settle.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_multicore -lChrono_core -o "$tmp/settle"
for c in 0 1 2 3; do echo "J,$c,$(od -An -v -tx1 "$tmp/c$c.json" | tr -d ' \n')"; done >"$out/vehicle-cosim-granular-omp.csv"
(cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "$tmp/settle" "$tmp/out" SMC \
    "$tmp/c0.json" 1e-4 "$tmp/c1.json" 5e-4 "$tmp/c2.json" 2e-4 "$tmp/c3.json" 2e-4) \
    | grep -E '^[CSB],' >>"$out/vehicle-cosim-granular-omp.csv"
# The files of the nodes, each line with its tokens as fields.
fields() { awk -v head="$1" '{ $1 = $1; gsub(/ /, ","); print head "," $0 }' "$2"; }
{
    for c in 0 1 2 3; do
        dir=$(ls -d "$tmp"/out/*"$c")
        fields "O,$c" "$dir/simulation/simulation_00001.dat"
        fields "K,$c" "$dir/checkpoint.dat"
    done
    dir=$(ls -d "$tmp"/out/*settled)
    for file in "$dir"/settling/*.dat; do
        frame=${file##*_}
        fields "N,1,$((10#${frame%.dat}))" "$file"
    done
    awk '{ v = $NF; if (v == "YES") v = 1; if (v == "NO") v = 0; print "I,1," NR "," v }' "$dir/settling_stats.info" | sed '$d'
} >>"$out/vehicle-cosim-granular-omp.csv"

mpicxx "${flags[@]}" -rdynamic "$tmp/rig.cpp" "$tmp/pmpi.cpp" -lChrono_vehicle_cosim -lChrono_vehicle -lChrono_multicore -lChrono_core -o "$tmp/rig"
mpi=(mpirun --oversubscribe)
[ "$(id -u)" = 0 ] && mpi+=(--allow-run-as-root)
(cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "${mpi[@]}" -n 3 "$tmp/rig" "$tmp/c4.json" 150 "$tmp/rig" "$root/data" SMC > "$tmp/rig.log")
{ echo "J,4,$(od -An -v -tx1 "$tmp/c4.json" | tr -d ' \n')"; for r in 0 1 2; do cat "$tmp/rig.$r"; done; } >"$out/vehicle-cosim-granular-rig.csv"

# The same with NSC contact.
nsc="$out/vehicle-cosim-granular-nsc.csv"
for c in 0 1; do echo "J,$c,$(od -An -v -tx1 "$tmp/c$c.json" | tr -d ' \n')"; done >"$nsc"
(cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "$tmp/settle" "$tmp/out_nsc" NSC "$tmp/c0.json" 1e-3 "$tmp/c1.json" 5e-4) \
    | grep -E '^[CSB],' >>"$nsc"
for c in 0 1; do
    dir=$(ls -d "$tmp"/out_nsc/*"$c")
    fields "O,$c" "$dir/simulation/simulation_00001.dat"
    fields "K,$c" "$dir/checkpoint.dat"
done >>"$nsc"
(cd "$tmp" && OMP_NUM_THREADS=1 OMPI_MCA_btl=self,vader "${mpi[@]}" -n 3 "$tmp/rig" "$tmp/c4.json" 70 "$tmp/rig_nsc" "$root/data" NSC > "$tmp/rig_nsc.log")
{ echo "J,4,$(od -An -v -tx1 "$tmp/c4.json" | tr -d ' \n')"; for r in 0 1 2; do cat "$tmp/rig_nsc.$r"; done; } >"$out/vehicle-cosim-granular-nsc-rig.csv"
