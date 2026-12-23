#!/usr/bin/env bash
# Usage: bash synchrono-agent-keys.sh BUILD OUT (shared Chrono_core)
# The keys of SynAgent and SynEnvironmentAgent before and after SetKey: the
# agent key starts at (0, 0) (SynAgent.h:45) and the messages at (-1, -1);
# SynEnvironmentAgent::SetKey sets the message keys but not the agent key.
# OUT/synchrono-agent-keys.csv: case (0 base agent, 1 environment agent),
# phase (0 constructed, 1 after SetKey(2, 5)), GetKey node and agent, GetID,
# and the source node and agent of the gathered state message, then of the
# description message (-2 when the agent has none).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-agent-keys.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/keys.cpp" <<'CPP'
#include "chrono_synchrono/agent/SynAgent.cpp"
#include "chrono_synchrono/agent/SynEnvironmentAgent.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMessageUtils.cpp"
#include "chrono_synchrono/flatbuffer/message/SynApproachMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynEnvironmentMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynMAPMessage.cpp"
#include "chrono_synchrono/flatbuffer/message/SynSPATMessage.cpp"
#include "chrono/physics/ChSystemNSC.h"
#include <cstdio>
using namespace chrono;
using namespace chrono::synchrono;

struct Plain : SynAgent {
    void InitializeZombie(ChSystem*) override {}
    void SynchronizeZombie(std::shared_ptr<SynMessage>) override {}
    void Update() override {}
    void GatherMessages(SynMessageList&) override {}
    void GatherDescriptionMessages(SynMessageList&) override {}
};

void row(int c, int phase, SynAgent& agent) {
    SynMessageList state, description;
    agent.GatherMessages(state);
    agent.GatherDescriptionMessages(description);
    auto source = [](SynMessageList& list) {
        return list.empty() ? AgentKey(-2, -2) : list[0]->GetSourceKey();
    };
    std::printf("%d,%d,%d,%d,%d,%d,%d,%d,%d\n", c, phase, agent.GetKey().GetNodeID(), agent.GetKey().GetAgentID(),
                agent.GetID(), source(state).GetNodeID(), source(state).GetAgentID(),
                source(description).GetNodeID(), source(description).GetAgentID());
}

int main() {
    ChSystemNSC system;
    Plain plain;
    SynEnvironmentAgent environment(&system);
    int c = 0;
    for (SynAgent* agent : {(SynAgent*)&plain, (SynAgent*)&environment}) {
        row(c, 0, *agent);
        agent->SetKey(AgentKey(2, 5));
        row(c, 1, *agent);
        c++;
    }
}
CPP
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" "$tmp/keys.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/keys"
"$tmp/keys" > "$out/synchrono-agent-keys.csv"
