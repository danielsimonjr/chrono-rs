#!/usr/bin/env bash
# Usage: bash synchrono-agent-keys.sh BUILD OUT (shared Chrono_core)
# The keys of SynAgent and SynEnvironmentAgent before and after SetKey: the
# agent key starts at (0, 0) (SynAgent.h:45) and the messages at (-1, -1);
# SynEnvironmentAgent::SetKey sets the message keys but not the agent key.
# OUT/synchrono-agent-keys.csv: case (0 base agent, 1 environment agent),
# phase (0 constructed, 1 after SetKey(2, 5)), GetKey node and agent, GetID,
# and the source node and agent of the gathered state message, then of the
# description message (-2 when the agent has none).
# Case 2, AgentKey operators: node and agent of two keys, operator==,
# operator<, GetUniqueID and operator() (as a signed 64-bit value) of the first.
# Case 3, GetFlatbuffersKey: node, agent, the node_id and agent_id of the
# struct, its size and its eight bytes as two little-endian 32-bit words, 0.
# Case 4, SynPose(ChVector3d, ChQuaternion): index, then GetFrame position and
# quaternion (e0..e3).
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
#include <cstdint>
#include <cstring>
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
    const int pairs[][4] = {{-1, -1, 0, -1}, {2, 0, 1, 3}, {1, 3, 2, 0}, {1, 1, 1, 1}, {0, 0, -1, -1},
                            {3, 2, 2, 3}, {2, 3, 3, 2}, {5, 0, 0, 5}, {40000, 39999, 40000, 40000}, {-3, 2, 1, 1}};
    for (auto& p : pairs) {
        AgentKey a(p[0], p[1]), b(p[2], p[3]);
        std::printf("2,%d,%d,%d,%d,%d,%d,%d,%lld\n", p[0], p[1], p[2], p[3], int(a == b), int(a < b), a.GetUniqueID(),
                    (long long)a(a));
    }
    const int keys[][2] = {{2, 5}, {-1, -1}, {0, 0}, {123456, -7}};
    for (auto& k : keys) {
        AgentKey key(k[0], k[1]);
        const SynFlatBuffers::AgentKey* fb = key.GetFlatbuffersKey();
        std::uint32_t words[2];
        std::memcpy(words, fb, sizeof words);
        std::printf("3,%d,%d,%d,%d,%d,%u,%u,0\n", k[0], k[1], fb->node_id(), fb->agent_id(), int(sizeof(*fb)), words[0],
                    words[1]);
        delete fb;
    }
    const double poses[][7] = {{0, 0, 0, 1, 0, 0, 0}, {1.5, -2.25, 3, 0.5, 0.5, -0.5, 0.5}, {0.1, 0.2, 0.3, 2, 0, 0, 0}};
    int i = 0;
    for (auto& p : poses) {
        SynPose pose(ChVector3d(p[0], p[1], p[2]), ChQuaternion<>(p[3], p[4], p[5], p[6]));
        auto& f = pose.GetFrame();
        std::printf("4,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", i++, f.GetPos().x(), f.GetPos().y(), f.GetPos().z(),
                    f.GetRot().e0(), f.GetRot().e1(), f.GetRot().e2(), f.GetRot().e3());
    }
    SynPose origin;
    std::printf("4,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", i, origin.GetFrame().GetPos().x(), origin.GetFrame().GetPos().y(),
                origin.GetFrame().GetPos().z(), origin.GetFrame().GetRot().e0(), origin.GetFrame().GetRot().e1(),
                origin.GetFrame().GetRot().e2(), origin.GetFrame().GetRot().e3());
}
CPP
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" "$tmp/keys.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/keys"
"$tmp/keys" > "$out/synchrono-agent-keys.csv"
