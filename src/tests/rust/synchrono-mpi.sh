#!/usr/bin/env bash
# Usage: bash synchrono-mpi.sh BUILD OUT [chrono_rs.wasm]
# Requires C++20, MPI and Chrono's pinned FlatBuffers headers. Supply
# FLATBUFFERS_INCLUDE_DIR if that submodule is outside the source tree.
# Build only the original communicator, message factory and serializers.
# The C++ run uses three real local ranks. Rust/Wasm replay in process.
# synchrono-packets.hex: one size-prefixed packet per rank per round, rank major.
# synchrono-mpi.csv: receiving rank, round, delivery index, source rank & agent
# (-1,-1 for quit), time, wheel count, then xyz/q/v/q_dt/a/q_dt2 for
# chassis and each wheel (no frames for quit).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-mpi.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_vehicle"
# A core-only build has no optional vehicle module switches.
sed '/^@.*@$/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
cat >"$tmp/reference.cpp" <<'CPP'
#include "chrono_synchrono/communication/SynCommunicator.cpp"
#include "chrono_synchrono/communication/mpi/SynMPICommunicator.cpp"
#include "chrono_synchrono/flatbuffer/SynFlatBuffersManager.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMessageUtils.cpp"
#include "chrono_synchrono/flatbuffer/message/SynWheeledVehicleMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynSimulationMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynApproachMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynCopterMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynEnvironmentMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMAPMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynSCMMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynSPATMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynTrackedVehicleMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMessageFactory.cpp"
#include "chrono_synchrono/communication/mpi/SynMPICommunicator.h"
#include "chrono_synchrono/flatbuffer/message/SynWheeledVehicleMessage.h"
#include "chrono_synchrono/flatbuffer/message/SynSimulationMessage.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
using namespace chrono;
using namespace chrono::synchrono;

void require(bool ok) {
    if (!ok) throw std::runtime_error("SynChrono trace mismatch");
}

SynPose pose(int rank, int agent, int part, double t) {
    const double spin = (part ? -10 : 2) * (rank + 1.);
    ChQuaternion<> q;
    q.SetFromAngleAxis((part == 2 ? 6.25 : 0.) + spin*t + t*t, part ? VECT_Y : VECT_Z);
    ChFrameMoving<> f({rank+t+t*t, agent+part*0.5, part ? 0.25 : 1.}, q);
    f.SetPosDt({1+2*t,0,0});
    f.SetPosDt2({2,0,0});
    f.SetAngVelParent((part ? VECT_Y : VECT_Z)*(spin+2*t));
    f.SetAngAccParent((part ? VECT_Y : VECT_Z)*2.);
    return SynPose(f);
}

// Generate a state for a rank-local vehicle with a broadcast destination.
std::shared_ptr<SynMessage> vehicle_state(int rank, int agent, double t) {
    auto m = chrono_types::make_shared<SynWheeledVehicleStateMessage>(AgentKey(rank,agent),AgentKey());
    std::vector<SynPose> wheels;
    for (int i=1; i<=2*agent; ++i)
        wheels.push_back(pose(rank,agent,i,t));
    m->SetState(t, pose(rank,agent,0,t), wheels);
    return m;
}

std::vector<double> values(const std::shared_ptr<SynMessage>& message) {
    if (auto sim = std::dynamic_pointer_cast<SynSimulationMessage>(message)) {
        require(sim->m_quit_sim);
        return {-1,-1,0,0};
    }
    auto m = std::dynamic_pointer_cast<SynWheeledVehicleStateMessage>(message);
    require(m && m->GetDestinationKey().GetNodeID()==-1 && m->GetDestinationKey().GetAgentID()==-1);
    std::vector<double> row;
    row.push_back(m->GetSourceKey().GetNodeID());
    row.push_back(m->GetSourceKey().GetAgentID());
    row.push_back(m->time);
    row.push_back(m->wheels.size());
    auto vec=[&](ChVector3d v){ row.insert(row.end(),{v.x(),v.y(),v.z()}); };
    auto quat=[&](ChQuaternion<> q){ row.insert(row.end(),{q.e0(),q.e1(),q.e2(),q.e3()}); };
    auto append=[&](SynPose& p) {
        auto& f = p.GetFrame();
        vec(f.GetPos()); quat(f.GetRot()); vec(f.GetPosDt()); quat(f.GetRotDt());
        vec(f.GetPosDt2()); quat(f.GetRotDt2());
    };
    append(m->chassis);
    for (auto& wheel: m->wheels) append(wheel);
    return row;
}

SynMessageList read(const std::string& hex) {
    std::vector<uint8_t> bytes;
    for (size_t i=0; i<hex.size(); i+=2)
        bytes.push_back(static_cast<uint8_t>(std::stoul(hex.substr(i,2), nullptr, 16)));
    flatbuffers::Verifier check(bytes.data(),bytes.size());
    require(SynFlatBuffers::VerifySizePrefixedBufferBuffer(check));
    SynMessageList messages;
    SynFlatBuffersManager decoder;
    decoder.ProcessBuffer(bytes, messages);
    return messages;
}

void compare(const char* cpp, const char* returned) {
    std::ifstream a(cpp), b(returned);
    std::string x, y;
    int count=0;
    while (std::getline(a,x)) {
        require(bool(std::getline(b,y)));
        auto expected=read(x);
        auto actual=read(y);
        require(expected.size()==actual.size());
        for (size_t i=0; i<expected.size(); ++i) {
            auto u=values(expected[i]), v=values(actual[i]);
            require(u.size()==v.size());
            for (size_t j=0; j<u.size(); ++j)
                require(std::abs(u[j]-v[j])<1e-11);
        }
        ++count;
    }
    require(count==15 && !std::getline(b,y));
}

int main(int argc, char** argv) {
    if (argc==4 && std::string(argv[1])=="verify") {
        compare(argv[2],argv[3]);
        return 0;
    }
    SynMPICommunicator comm(argc,argv);
    require(comm.GetNumRanks()==3);
    const int rank=comm.GetRank();
    const auto path=std::string(argv[1])+"/"+std::to_string(rank);
    std::ofstream trace(path+".csv"), packets(path+".hex");
    trace << std::setprecision(17);
    packets << std::hex << std::setfill('0');
    SynFlatBuffersManager capture;
    for (int round=0; round<5; ++round) {
        const double times[]={0.,0.011,0.027,0.061};
        SynMessageList messages;
        if (round==4) {
            if (rank==1) messages.push_back(chrono_types::make_shared<SynSimulationMessage>(AgentKey(),AgentKey(),true));
        } else {
            if (rank==0) messages.push_back(vehicle_state(rank,2,times[round]));
            if (rank!=2 || round!=1) messages.push_back(vehicle_state(rank,1,times[round]));
        }
        // Encode exactly the outgoing list with a second manager, including
        // the initially finished empty buffer and the per-round Reset.
        for (auto& m : messages) capture.AddMessage(m);
        capture.Finish();
        for (auto byte : capture.ToMessageBuffer()) packets<<std::setw(2)<<int(byte);
        packets<<'\n';
        capture.Reset();
        comm.AddOutgoingMessages(messages);
        comm.Synchronize();
        int order=0;
        for (auto& m : comm.GetMessages()) {
            trace<<rank<<','<<round<<','<<order++;
            for (double value : values(m)) trace<<','<<value;
            trace<<'\n';
        }
        comm.Reset();
    }
    require(trace.good() && packets.good());
}
CPP
mpi=()
if [[ -n ${MPI_INCLUDE_DIR:-} ]]; then
    mpi=(-isystem "$MPI_INCLUDE_DIR" "${MPI_LIBRARY:?Provide a matching shared MPI library}")
fi
"${MPICXX:-mpicxx}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$build" -I"$tmp" -isystem "$inc" -isystem "$fb" "$tmp/reference.cpp" \
    "${mpi[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" -Wl,--gc-sections -lChrono_core -o "$tmp/reference"
"${MPIEXEC:-mpiexec}" -n 3 "$tmp/reference" "$tmp"
cat "$tmp"/{0,1,2}.csv > "$out/synchrono-mpi.csv"
cat "$tmp"/{0,1,2}.hex > "$out/synchrono-packets.hex"
if [[ -n ${3:-} ]]; then
    node "$(dirname "$0")/../../../rust/tests/synchrono_mpi.mjs" "$3" "$out"
    "$tmp/reference" verify "$out/synchrono-packets.hex" "$out/wasm.hex"
fi
