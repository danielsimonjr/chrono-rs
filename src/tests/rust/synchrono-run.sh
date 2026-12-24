#!/usr/bin/env bash
# Usage: bash synchrono-run.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# Runs of two nodes (node 0: wheeled; node 1: tracked and copter) and of three
# nodes (0: wheeled; 1: tracked; 2: copter and wheeled) for three heartbeats.
# Each node sends one SynFlatBuffersManager packet per heartbeat; every other node
# makes its zombies with the real SynAgentFactory from the description packets and
# gives each state message to the zombie of its source with the real
# SynchronizeZombie of SynWheeledVehicleAgent, SynTrackedVehicleAgent and
# SynCopterAgent. Build requirements as in synchrono-zombies.sh.
# synchrono-run.hex: "run node step hex": the packet of each node (step 0: descriptions).
# synchrono-run.csv, headerless: run,node,step,zombie node,zombie agent,body,
#   reference pos xyz and rot wxyz, COM pos xyz and rot wxyz (the zombies of that node).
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
// Standard headers first: the agents' zombie lists are private.
#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>
#define private public
#define protected public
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
#include "chrono_synchrono/agent/SynWheeledVehicleAgent.cpp"
#include "chrono_synchrono/agent/SynTrackedVehicleAgent.cpp"
#include "chrono_synchrono/agent/SynCopterAgent.cpp"
#include "chrono_synchrono/agent/SynSCMTerrainAgent.cpp"
#include "chrono_synchrono/agent/SynEnvironmentAgent.cpp"
#include "chrono_synchrono/agent/SynAgentFactory.cpp"
#undef private
#undef protected
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/core/ChDataPath.h"
using namespace chrono;
using namespace chrono::synchrono;

// One run: every node owns agents; at each heartbeat each node sends one
// packet with the state of its agents, and every other node gives each
// message to the zombie of its source (SynChronoManager::DistributeMessages).
static std::ofstream csv("synchrono-run.csv"), hexfile("synchrono-run.hex");

static std::vector<uint8_t> pack(const SynMessageList& list) {
    SynFlatBuffersManager manager;
    manager.Reset();
    for (auto& m : list)
        manager.AddMessage(m);
    manager.Finish();
    return manager.ToMessageBuffer();
}

static void hex(int run, int node, int step, const std::vector<uint8_t>& bytes) {
    std::ostringstream s;
    for (auto b : bytes)
        s << std::hex << std::setw(2) << std::setfill('0') << int(b);
    hexfile << run << ' ' << node << ' ' << step << ' ' << s.str() << '\n';
}

static SynPose pose(double s) {
    ChQuaternion<> q;
    q.SetFromAngleAxis(0.4 + 0.3 * s, ChVector3d(2, -1, 2) / 3.0);
    return SynPose(ChVector3d(3 * s - 1, 0.5 * s * s, 1.25 + 0.1 * s), q);
}

static std::vector<SynPose> poses(int n, double s) {
    std::vector<SynPose> v;
    for (int i = 0; i < n; ++i)
        v.push_back(pose(s + 0.37 * (i + 1)));
    return v;
}

static void put(const ChFrame<>& f) {
    auto p = f.GetPos();
    auto q = f.GetRot();
    csv << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ','
        << q.e3();
}

// The descriptions and states of agent `kind` (0 wheeled, 1 tracked, 2 copter).
static std::shared_ptr<SynMessage> description(int kind, AgentKey key) {
    if (kind == 0) {
        auto d = chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(key);
        d->SetVisualizationFiles("hmmwv/hmmwv_chassis.obj", "hmmwv/hmmwv_rim.obj", "hmmwv/hmmwv_tire_left.obj");
        d->SetNumWheels(4);
        return d;
    }
    if (kind == 1) {
        auto d = chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(key);
        d->SetVisualizationFiles("M113/meshes/Chassis.obj", "M113/meshes/TrackShoeBand.obj",
                                 "M113/meshes/SprocketBand_L.obj", "M113/meshes/SprocketBand_R.obj",
                                 "M113/meshes/Idler_L.obj", "M113/meshes/Idler_R.obj", "M113/meshes/Roller_L.obj",
                                 "M113/meshes/Roller_R.obj");
        d->SetNumAssemblyComponents(4, 2, 2, 4);
        return d;
    }
    auto d = chrono_types::make_shared<SynCopterDescriptionMessage>(key);
    d->SetVisualizationFiles("robot/copters/hexi_body.obj", "robot/copters/prop.obj");
    d->SetNumProps(6);
    return d;
}

static std::shared_ptr<SynMessage> state(int kind, AgentKey key, double t) {
    const double s = t + key.GetNodeID() + 0.25 * key.GetAgentID();
    if (kind == 0) {
        auto m = chrono_types::make_shared<SynWheeledVehicleStateMessage>(key, AgentKey());
        m->SetState(t, pose(s), poses(4, s));
        return m;
    }
    if (kind == 1) {
        auto m = chrono_types::make_shared<SynTrackedVehicleStateMessage>(key);
        m->SetState(t, pose(s), poses(4, s + 1), poses(2, s + 2), poses(2, s + 3), poses(4, s + 4));
        return m;
    }
    auto m = chrono_types::make_shared<SynCopterStateMessage>(key);
    m->SetState(t, pose(s), poses(6, s + 5));
    return m;
}

static void run(int index, const std::vector<std::vector<int>>& nodes, int steps) {
    const int n = static_cast<int>(nodes.size());
    std::vector<std::vector<uint8_t>> packets(n);
    // Initialize: descriptions are exchanged and every node makes the zombies of the others.
    for (int node = 0; node < n; ++node) {
        SynMessageList list;
        for (size_t a = 0; a < nodes[node].size(); ++a)
            list.push_back(description(nodes[node][a], AgentKey(node, static_cast<int>(a) + 1)));
        packets[node] = pack(list);
        hex(index, node, 0, packets[node]);
    }
    ChSystemNSC sys;
    std::vector<std::map<AgentKey, std::shared_ptr<SynAgent>>> zombies(n);
    for (int node = 0; node < n; ++node)
        for (int other = 0; other < n; ++other) {
            if (other == node)
                continue;
            SynMessageList decoded;
            SynFlatBuffersManager manager;
            auto bytes = packets[other];
            manager.ProcessBuffer(bytes, decoded);
            for (auto& m : decoded) {
                auto z = SynAgentFactory::CreateAgent(m);
                z->SetKey(m->GetSourceKey());
                z->InitializeZombie(&sys);
                zombies[node][m->GetSourceKey()] = z;
            }
        }
    for (int step = 1; step <= steps; ++step) {
        const double t = 0.01 * (step - 1);
        for (int node = 0; node < n; ++node) {
            SynMessageList list;
            for (size_t a = 0; a < nodes[node].size(); ++a)
                list.push_back(state(nodes[node][a], AgentKey(node, static_cast<int>(a) + 1), t));
            packets[node] = pack(list);
            hex(index, node, step, packets[node]);
        }
        for (int node = 0; node < n; ++node) {
            for (int other = 0; other < n; ++other) {
                if (other == node)
                    continue;
                SynMessageList decoded;
                SynFlatBuffersManager manager;
                auto bytes = packets[other];
                manager.ProcessBuffer(bytes, decoded);
                for (auto& m : decoded)
                    zombies[node].at(m->GetSourceKey())->SynchronizeZombie(m);
            }
            for (auto& [key, z] : zombies[node]) {
                std::vector<std::shared_ptr<ChBody>> bodies;
                if (auto w = std::dynamic_pointer_cast<SynWheeledVehicleAgent>(z)) {
                    bodies.push_back(w->m_zombie_body);
                    bodies.insert(bodies.end(), w->m_wheel_list.begin(), w->m_wheel_list.end());
                } else if (auto v = std::dynamic_pointer_cast<SynTrackedVehicleAgent>(z)) {
                    bodies.push_back(v->m_zombie_body);
                    for (auto* list : {&v->m_track_shoe_list, &v->m_sprocket_list, &v->m_idler_list, &v->m_road_wheel_list})
                        bodies.insert(bodies.end(), list->begin(), list->end());
                } else if (auto c = std::dynamic_pointer_cast<SynCopterAgent>(z)) {
                    bodies.push_back(c->m_zombie_body);
                    bodies.insert(bodies.end(), c->m_prop_list.begin(), c->m_prop_list.end());
                }
                for (size_t b = 0; b < bodies.size(); ++b) {
                    csv << index << ',' << node << ',' << step << ',' << key.GetNodeID() << ',' << key.GetAgentID() << ','
                        << b;
                    put(bodies[b]->GetFrameRefToAbs());
                    put(bodies[b]->GetFrameCOMToAbs());
                    csv << '\n';
                }
            }
        }
    }
}

int main() {
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(CHRONO_DATA) + "/");
    vehicle::SetVehicleDataPath(std::string(CHRONO_DATA) + "/vehicle/");
    run(2, {{0}, {1, 2}}, 3);
    run(3, {{0}, {1}, {2, 0}}, 3);
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -DCHRONO_DATA="\"$root/data\"" \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" reference.cpp \
    "$root/src/chrono_vehicle/ChVehicleDataPath.cpp" \
    -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -Wl,--unresolved-symbols=ignore-all -o reference
./reference
