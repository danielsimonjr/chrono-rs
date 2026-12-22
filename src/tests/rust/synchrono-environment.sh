#!/usr/bin/env bash
# Usage: bash synchrono-environment.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# The real SynEnvironmentAgent (traffic-light schedules over SynMAPMessage and
# SynSPATMessage) on a ChSystemNSC whose time the generator sets, with no MPI,
# vehicle library or vehicle model. Needs a build configured with
# CH_ENABLE_MODULE_VEHICLE (for ChConfigVehicle.h), C++20 and the pinned
# FlatBuffers headers.
# synchrono-environment.csv, headerless, one row per Update or SetColor call:
#   step,time,call (0 Update, 1 SetColor),SPAT lane count,
#   then intersection,approach,lane,color for every SPAT lane (0 green, 1 yellow, 2 red)
# synchrono-environment.hex: "step hex" per row, the size-prefixed buffer of the
# message that GatherMessages returns, written by SynFlatBuffersManager.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory configured with the vehicle module}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
lib=$(dirname "$(find "$build" -name 'libChrono_core.so' -print -quit)")
cat > "$out/reference.cpp" <<'CPP'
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
#include "chrono_synchrono/agent/SynAgent.cpp"
#include "chrono_synchrono/agent/SynEnvironmentAgent.cpp"
#include "chrono/physics/ChSystemNSC.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;
using namespace chrono::synchrono;

static std::ofstream csv("synchrono-environment.csv"), hexfile("synchrono-environment.hex");
static int step = 0;

static void emit(SynEnvironmentAgent& agent, double time, int call) {
    SynMessageList list;
    agent.GatherMessages(list);
    auto env = std::dynamic_pointer_cast<SynEnvironmentMessage>(list.at(0));
    csv << step << ',' << time << ',' << call << ',' << env->spat_message->lanes.size();
    for (auto& l : env->spat_message->lanes)
        csv << ',' << l.intersection << ',' << l.approach << ',' << l.lane << ',' << static_cast<int>(l.color);
    csv << '\n';
    SynFlatBuffersManager manager;
    manager.Reset();
    for (auto& m : list)
        manager.AddMessage(m);
    manager.Finish();
    std::ostringstream s;
    for (auto b : manager.ToMessageBuffer())
        s << std::hex << std::setw(2) << std::setfill('0') << int(b);
    hexfile << step << ' ' << s.str() << '\n';
    ++step;
}

static ApproachLane lane(double width, double y) {
    return ApproachLane(width, std::vector<ChVector3d>{{20, y, 0}, {0, y, 0.5}});
}

int main() {
    csv << std::setprecision(17);
    ChSystemNSC sys;
    SynEnvironmentAgent agent(&sys);
    // RED a, GREEN b, YELLOW c, then RED again; one change per Update, the next
    // change measured from the time of that Update.
    int l0 = agent.AddLane(0, 0, lane(3.5, 0), LaneColor::RED, {2, 1.5, 0.5});
    int l1 = agent.AddLane(0, 0, lane(3.25, 3.5), LaneColor::GREEN, {1, 0.25});
    int l2 = agent.AddLane(1, 2, lane(4, -10), LaneColor::YELLOW, {0.75});
    int l3 = agent.AddLane(0, 1, lane(3, 7), LaneColor::RED, {0, 1});
    if (l0 != 0 || l1 != 1 || l2 != 0 || l3 != 0)
        return 1;
    // SynChronoManager::AddAgent sets the key after the lanes exist.
    agent.SetKey(AgentKey(3, 1));
    const double times[] = {0,   0.1, 0.5, 0.75, 0.999, 1.0, 1.25, 1.3, 2.0, 2.0,
                            2.6, 4.9, 5.0, 5.5,  6.25,  7.0, 7.0,  8.5, 9.0, 12.0};
    for (double t : times) {
        sys.SetChTime(t);
        agent.Update();
        emit(agent, t, 0);
        if (t == 2.6) {
            // A manual color does not alter the cycle; an unknown lane is appended.
            agent.SetColor(0, 0, 1, LaneColor::RED);
            emit(agent, t, 1);
            agent.SetColor(2, 0, 0, LaneColor::GREEN);
            emit(agent, t, 1);
        }
    }
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" reference.cpp \
    "$root/src/chrono_vehicle/ChVehicleDataPath.cpp" \
    -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -o reference
./reference
