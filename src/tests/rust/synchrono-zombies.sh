#!/usr/bin/env bash
# Usage: bash synchrono-zombies.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# Zombies of the real SynAgentFactory, SynWheeledVehicleAgent, SynTrackedVehicleAgent,
# SynCopterAgent, SynSCMTerrainAgent and SynEnvironmentAgent classes: descriptions
# and states go through SynFlatBuffersManager buffers, then CreateAgent, SetKey,
# InitializeZombie and SynchronizeZombie as SynChronoManager calls them. Needs a
# build configured with CH_ENABLE_MODULE_VEHICLE (for ChConfigVehicle.h), C++20 and
# the pinned FlatBuffers headers. The vehicle library is not linked: the vehicle
# model methods that the agents reference in Update are never called (no model is
# attached), so the link ignores their symbols.
# synchrono-zombies.hex: "step hex" per line, the buffer of step 0 (descriptions)
# and of every state step.
# synchrono-zombies.csv, headerless:
#   body,step,zombie,body,meshes (names joined by ;),reference pos xyz and rot wxyz,COM pos xyz and rot wxyz
#   null,zombie,list (0 shoes, 1 sprockets, 2 idlers, 3 road wheels),index  (an entry InitializeZombie leaves empty)
# Zombies: 0 wheeled (1,1), 1 tracked (1,2), 2 copter (2,1), 3 SCM (2,2), 4 environment (3,1),
# 5 tracked with odd counts (3,2), never synchronized.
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

static std::ofstream csv("synchrono-zombies.csv"), hexfile("synchrono-zombies.hex");

static SynMessageList roundtrip(int step, SynMessageList list) {
    SynFlatBuffersManager manager;
    manager.Reset();
    for (auto& m : list)
        manager.AddMessage(m);
    manager.Finish();
    auto bytes = manager.ToMessageBuffer();
    std::ostringstream s;
    for (auto b : bytes)
        s << std::hex << std::setw(2) << std::setfill('0') << int(b);
    hexfile << step << ' ' << s.str() << '\n';
    SynMessageList decoded;
    manager.ProcessBuffer(bytes, decoded);
    return decoded;
}

static SynPose pose(double s) {
    ChQuaternion<> q;
    q.SetFromAngleAxis(0.4 + 0.3 * s, ChVector3d(2, -1, 2) / 3.0);
    ChFrameMoving<> f(ChVector3d(3 * s - 1, 0.5 * s * s, 1.25 + 0.1 * s), q);
    f.SetPosDt({s, 2, -s});
    f.SetRotDt({0.01, -0.02 * s, 0.03, 0.04});
    f.SetPosDt2({0.5, s, 0.25});
    f.SetRotDt2({0.1, 0.2, -0.3 * s, 0.4});
    return SynPose(f);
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

static void body(int step, int zombie, int index, const std::shared_ptr<ChBody>& b) {
    csv << "body," << step << ',' << zombie << ',' << index << ',';
    bool first = true;
    for (auto& shape : b->GetVisualModel()->GetShapeInstances()) {
        auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(shape.shape);
        csv << (first ? "" : ";") << (mesh ? mesh->GetName() : std::string("?"));
        first = false;
    }
    put(b->GetFrameRefToAbs());
    put(b->GetFrameCOMToAbs());
    csv << '\n';
}

int main() {
    csv << std::setprecision(17);
    SetChronoDataPath(std::string(CHRONO_DATA) + "/");
    vehicle::SetVehicleDataPath(std::string(CHRONO_DATA) + "/vehicle/");
    const AgentKey keys[] = {AgentKey(1, 1), AgentKey(1, 2), AgentKey(2, 1), AgentKey(2, 2), AgentKey(3, 1), AgentKey(3, 2)};

    // Step 0: the descriptions.
    auto wheeled = chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(keys[0]);
    wheeled->SetVisualizationFiles("hmmwv/hmmwv_chassis.obj", "hmmwv/hmmwv_rim.obj", "hmmwv/hmmwv_tire_left.obj");
    wheeled->SetNumWheels(4);
    auto tracked = chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(keys[1]);
    tracked->SetVisualizationFiles("M113/meshes/Chassis.obj", "M113/meshes/TrackShoeBand.obj",
                                   "M113/meshes/SprocketBand_L.obj", "M113/meshes/SprocketBand_R.obj",
                                   "M113/meshes/Idler_L.obj", "M113/meshes/Idler_R.obj", "M113/meshes/Roller_L.obj",
                                   "M113/meshes/Roller_R.obj");
    tracked->SetNumAssemblyComponents(5, 2, 2, 4);
    auto copter = chrono_types::make_shared<SynCopterDescriptionMessage>(keys[2]);
    copter->SetVisualizationFiles("robot/copters/hexi_body.obj", "robot/copters/prop.obj");
    copter->SetNumProps(6);
    auto scm = chrono_types::make_shared<SynSCMMessage>(keys[3]);
    auto environment = chrono_types::make_shared<SynEnvironmentMessage>(keys[4]);
    auto odd = chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(keys[5]);
    odd->SetVisualizationFiles("", "", "", "", "", "", "", "");
    odd->SetNumAssemblyComponents(3, 3, 1, 5);

    ChSystemNSC sys;
    std::vector<std::shared_ptr<SynAgent>> zombies;
    for (auto& m : roundtrip(0, {wheeled, tracked, copter, scm, environment, odd})) {
        auto z = SynAgentFactory::CreateAgent(m);
        z->SetKey(m->GetSourceKey());  // SynChronoManager::AddZombie
        z->InitializeZombie(&sys);
        zombies.push_back(z);
    }
    auto w = std::dynamic_pointer_cast<SynWheeledVehicleAgent>(zombies[0]);
    auto t = std::dynamic_pointer_cast<SynTrackedVehicleAgent>(zombies[1]);
    auto c = std::dynamic_pointer_cast<SynCopterAgent>(zombies[2]);
    auto o = std::dynamic_pointer_cast<SynTrackedVehicleAgent>(zombies[5]);
    if (!w || !t || !c || !o || !std::dynamic_pointer_cast<SynSCMTerrainAgent>(zombies[3]) ||
        !std::dynamic_pointer_cast<SynEnvironmentAgent>(zombies[4]))
        return 1;
    // AddMeshToVector(left, right) pairs entries from both ends; an odd count leaves the middle empty.
    const std::vector<std::shared_ptr<ChBodyAuxRef>>* lists[] = {&o->m_track_shoe_list, &o->m_sprocket_list,
                                                                 &o->m_idler_list, &o->m_road_wheel_list};
    for (int k = 0; k < 4; ++k)
        for (size_t i = 0; i < lists[k]->size(); ++i)
            if (!(*lists[k])[i])
                csv << "null,5," << k << ',' << i << '\n';

    auto dump = [&](int step) {
        int n = 0;
        body(step, 0, n++, w->m_zombie_body);
        for (auto& b : w->m_wheel_list)
            body(step, 0, n++, b);
        n = 0;
        body(step, 1, n++, t->m_zombie_body);
        for (auto* list : {&t->m_track_shoe_list, &t->m_sprocket_list, &t->m_idler_list, &t->m_road_wheel_list})
            for (auto& b : *list)
                body(step, 1, n++, b);
        n = 0;
        body(step, 2, n++, c->m_zombie_body);
        for (auto& b : c->m_prop_list)
            body(step, 2, n++, b);
    };
    dump(0);

    for (int step = 1; step <= 3; ++step) {
        const double s = 0.5 * step;
        auto ws = chrono_types::make_shared<SynWheeledVehicleStateMessage>(keys[0], AgentKey());
        ws->SetState(s, pose(s), poses(step == 2 ? 2 : 4, s));  // step 2 moves only two wheels
        auto ts = chrono_types::make_shared<SynTrackedVehicleStateMessage>(keys[1]);
        ts->SetState(s, pose(s + 0.1), poses(step == 3 ? 3 : 5, s + 1), poses(2, s + 2), poses(2, s + 3),
                     poses(4, s + 4));
        auto cs = chrono_types::make_shared<SynCopterStateMessage>(keys[2]);
        cs->SetState(s, pose(s + 0.2), poses(6, s + 5));
        auto ss = chrono_types::make_shared<SynSCMMessage>(keys[3]);
        ss->modified_nodes = {{ChVector2i(1, 2), -0.25 * step}, {ChVector2i(-3, 4), 0.125}};
        auto decoded = roundtrip(step, {ws, ts, cs, ss});
        // SynChronoManager::DistributeMessages: each message goes to the zombie of its source.
        for (auto& m : decoded)
            for (size_t k = 0; k < 5; ++k)
                if (keys[k] == m->GetSourceKey())
                    zombies[k]->SynchronizeZombie(m);
        // A message of another kind changes nothing.
        if (step == 3) {
            w->SynchronizeZombie(decoded[2]);
            t->SynchronizeZombie(decoded[0]);
            c->SynchronizeZombie(decoded[1]);
        }
        dump(step);
    }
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
