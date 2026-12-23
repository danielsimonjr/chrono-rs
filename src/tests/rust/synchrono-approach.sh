#!/usr/bin/env bash
# Usage: bash synchrono-approach.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# SynApproachMessage as a top-level message: the buffers that the real
# SynFlatBuffersManager writes, the message that the class's own
# ConvertFromFlatBuffers reads back, and whether SynMessageFactory accepts it
# (it has no branch for Type_Approach_State and throws). Needs C++20 and the
# pinned FlatBuffers headers.
# synchrono-approach.hex: "case hex" per buffer.
# synchrono-approach.csv: case,index,factory (1 accepted, 0 throws),source
# node,source agent,destination node,destination agent,time,lane count, then
# width, point count and x,y,z of each point for each lane.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-approach.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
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
#include "chrono_synchrono/flatbuffer/SynFlatBuffersManager.cpp"
#include <fstream>
#include <iomanip>
#include <sstream>
using namespace chrono;
using namespace chrono::synchrono;

std::ofstream hexfile, csvfile;

void emit(const std::string& name, SynMessageList list) {
    SynFlatBuffersManager manager;
    manager.Reset();
    for (auto& m : list)
        manager.AddMessage(m);
    manager.Finish();
    auto bytes = manager.ToMessageBuffer();
    std::ostringstream h;
    for (auto b : bytes)
        h << std::hex << std::setw(2) << std::setfill('0') << int(b);
    hexfile << name << ' ' << h.str() << '\n';
    int accepted = 1;
    try {
        std::vector<uint8_t> data = bytes;
        SynMessageList decoded;
        manager.ProcessBuffer(data, decoded);
    } catch (const std::exception&) {
        accepted = 0;
    }
    // Read each message with the class itself, past the factory.
    auto buffer = SynFlatBuffers::GetSizePrefixedBuffer(bytes.data());
    int index = 0;
    for (auto message : *buffer->buffer()) {
        std::ostringstream os;
        os << std::setprecision(17) << name << ',' << index++ << ',' << accepted;
        auto s = message->source_key();
        auto d = message->destination_key();
        os << ',' << s->node_id() << ',' << s->agent_id() << ',' << d->node_id() << ',' << d->agent_id();
        if (message->message_type() == SynFlatBuffers::Type_Approach_State) {
            SynApproachMessage approach(AgentKey(s->node_id(), s->agent_id()), AgentKey(d->node_id(), d->agent_id()));
            approach.ConvertFromFlatBuffers(message);
            os << ',' << approach.time << ',' << approach.lanes.size();
            for (auto& lane : approach.lanes) {
                os << ',' << lane.width << ',' << lane.controlPoints.size();
                for (auto& p : lane.controlPoints)
                    os << ',' << p.x() << ',' << p.y() << ',' << p.z();
            }
        } else {
            os << ",-1,-1";
        }
        csvfile << os.str() << '\n';
    }
}

int main() {
    hexfile.open("synchrono-approach.hex", std::ios::binary);
    csvfile.open("synchrono-approach.csv", std::ios::binary);
    AgentKey a(1, 2), b(0, 0), c(3, 4), all;
    auto lanes = chrono_types::make_shared<SynApproachMessage>(a, all);
    lanes->time = 2.25;
    lanes->lanes.push_back(ApproachLane(3.5, {ChVector3d(0, 1, 2), ChVector3d(-10.5, 0.125, -0.0), ChVector3d(1e-300, -7, 1e300)}));
    lanes->lanes.push_back(ApproachLane(-0.0, {}));
    lanes->lanes.push_back(ApproachLane(2.75, {ChVector3d(4, 5, 6)}));
    emit("approach_lanes", {lanes});
    emit("approach_empty", {chrono_types::make_shared<SynApproachMessage>(b, c)});
    auto quit = chrono_types::make_shared<SynSimulationMessage>(a, b, true);
    emit("approach_batch", {quit, lanes, chrono_types::make_shared<SynApproachMessage>(c, a)});
    return 0;
}
CPP
# A build without Chrono::Vehicle has no ChConfigVehicle.h: write one without options.
mkdir -p "$tmp/include/chrono_vehicle"
if [ ! -f "$build/chrono_vehicle/ChConfigVehicle.h" ]; then
    sed 's/^@.*@$//' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/include/chrono_vehicle/ChConfigVehicle.h"
fi
cd "$tmp"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$build" -I"$tmp/include" -isystem "$inc" -isystem "$fb" reference.cpp \
    "$root/src/chrono_vehicle/ChVehicleDataPath.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -Wl,--gc-sections -o reference
./reference
cp synchrono-approach.hex synchrono-approach.csv "$out/"
