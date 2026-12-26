#!/usr/bin/env bash
# Usage: bash synchrono-exchange.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# SynChronoManager.cpp, SynMPICommunicator.cpp and SynAgentFactory.cpp of three
# ranks on threads, SynWheeledVehicleAgent::Update of a real ChWheeledVehicle
# object, SynDataPath.cpp and the functions of SynFlatBuffers_generated.h.
# mpi.h is a stand-in over shared memory and a barrier of the threads, which
# records every call with its arguments. Every other source is the original. Build requirements as in
# synchrono-zombies.sh.
# synchrono-exchange.csv, headerless, "rank,row,values": 1 AddAgent (result,
#   key); 2 Initialize (result, zombies, agents, communicator initialized);
#   3 one zombie (key, bodies); 4 Synchronize (time, updates of the first
#   agent, is ok, next time, zombies, messages of each agent); 5 a message of
#   ProcessMessage (synchronize index, agent, source key, time, type); 6
#   RegisterZombie (agent, zombie key); 7 a refused call after Initialize
#   (which, result); 8 Initialize without a communicator (result, ok); 9
#   MPI rank and count; 10 Barrier (the ranks that have arrived when it ends);
#   11 AddZombie; 12 m_initialized of a SynCommunicator before and after its
#   Initialize (SynMPICommunicator overrides it, so row 2 has 0); 13 an MPI
#   call of the rank, in order: 0 MPI_Init (argc), 1 MPI_Comm_rank, 2
#   MPI_Comm_size, 3 MPI_Barrier (communicator each), 4 MPI_Allgather (the int
#   sent, count, type, count, type, communicator), 5 MPI_Allgatherv (32-bit
#   FNV-1a of the bytes sent, count, type, lengths, displacements, type,
#   communicator), 6 MPI_Finalize; the values of the stand-in are
#   MPI_COMM_WORLD 0, MPI_INT 1, MPI_BYTE 2.
#   Row 20 of rank 0 is Update: vehicle, time, wheel count, chassis motion
#   (pos, rot, v, omega, a, alpha), chassis pose (pos, rot and their first and
#   second derivatives); row 21 one wheel: vehicle, index, offset, motion, pose.
# synchrono-exchange.txt, tab separated: "statistics" (last, total, text with
#   \n as |); "path" (GetSynchronoDataPath, file, GetSynchronoDataFile); "enum"
#   (name, values, names, name of -1 and of the first value above); "trait"
#   (union, class, value); "zero" (bytes of AgentKey() and NodeLevel()).
# synchrono-schema.txt: "buffer sized name hex cut flip bump": the verdicts of
#   VerifySizePrefixedBufferBuffer (sized 1) or VerifyBufferBuffer (0) for each
#   shorter length, for each byte xor 0xff and for each byte plus 1; "union hex
#   type value count": message_as_* and description_as_* of an Agent State or
#   Description; "types union hex verdict": VerifyTypeVector.
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
lib=$(dirname "$(find "$build" -name 'libChrono_core.so' -print -quit)")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/synchrono-exchange.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_vehicle" "$tmp/chrono_synchrono"
# No FastDDS: the manager compiles without its DDS branches.
sed '/#cmakedefine/d;/^@.*@$/d' "$root/src/chrono_synchrono/SynConfig.h.in" > "$tmp/chrono_synchrono/SynConfig.h"
sed '/^@.*@$/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
cat > "$tmp/mpi.h" <<'CPP'
// Stand-in: the MPI calls of SynMPICommunicator for ranks on threads, each recorded with its arguments.
#pragma once
#include <barrier>
#include <cstdint>
#include <cstring>
#include <vector>
enum { MPI_COMM_WORLD, MPI_INT, MPI_BYTE };
namespace ranks {
constexpr int COUNT = 3;
inline thread_local int rank = 0;
inline const void* sent[COUNT];
inline std::barrier<> gate(COUNT);
inline thread_local std::vector<std::vector<double>> calls;
inline void exchange(const void* in, char* out, const int* lengths, const int* starts) {
    sent[rank] = in;
    gate.arrive_and_wait();
    for (int i = 0; i < COUNT; ++i)
        std::memcpy(out + starts[i], sent[i], lengths[i]);
    gate.arrive_and_wait();
}
}
inline int MPI_Init(int* argc, char***) { ranks::calls.push_back({0, double(*argc)}); return 0; }
inline int MPI_Finalize() { ranks::calls.push_back({6}); return 0; }
inline int MPI_Comm_rank(int comm, int* r) { ranks::calls.push_back({1, double(comm)}); *r = ranks::rank; return 0; }
inline int MPI_Comm_size(int comm, int* n) { ranks::calls.push_back({2, double(comm)}); *n = ranks::COUNT; return 0; }
inline int MPI_Barrier(int comm) { ranks::calls.push_back({3, double(comm)}); ranks::gate.arrive_and_wait(); return 0; }
inline int MPI_Allgatherv(const void* in, int count, int type, void* out, const int* lengths, const int* starts,
                          int out_type, int comm) {
    std::uint32_t hash = 2166136261u;
    for (int i = 0; i < count; ++i)
        hash = (hash ^ static_cast<const std::uint8_t*>(in)[i]) * 16777619u;
    std::vector<double> call{5, double(hash), double(count), double(type)};
    call.insert(call.end(), lengths, lengths + ranks::COUNT);
    call.insert(call.end(), starts, starts + ranks::COUNT);
    call.insert(call.end(), {double(out_type), double(comm)});
    ranks::calls.push_back(call);
    ranks::exchange(in, static_cast<char*>(out), lengths, starts);
    return 0;
}
inline int MPI_Allgather(const void* in, int count, int type, void* out, int out_count, int out_type, int comm) {
    ranks::calls.push_back({4, double(*static_cast<const int*>(in)), double(count), double(type), double(out_count),
                            double(out_type), double(comm)});
    int lengths[ranks::COUNT], starts[ranks::COUNT];
    for (int i = 0; i < ranks::COUNT; ++i) {
        lengths[i] = sizeof(int);
        starts[i] = i * static_cast<int>(sizeof(int));
    }
    ranks::exchange(in, static_cast<char*>(out), lengths, starts);
    return 0;
}
CPP
cat > "$tmp/reference.cpp" <<'CPP'
// Standard headers first: the tests read private members.
#include <algorithm>
#include <any>
#include <array>
#include <atomic>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include "mpi.h"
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
#include "chrono_synchrono/communication/SynCommunicator.cpp"
#include "chrono_synchrono/communication/mpi/SynMPICommunicator.cpp"
#include "chrono_synchrono/agent/SynAgent.cpp"
#include "chrono_synchrono/agent/SynWheeledVehicleAgent.cpp"
#include "chrono_synchrono/agent/SynTrackedVehicleAgent.cpp"
#include "chrono_synchrono/agent/SynCopterAgent.cpp"
#include "chrono_synchrono/agent/SynSCMTerrainAgent.cpp"
#include "chrono_synchrono/agent/SynEnvironmentAgent.cpp"
#include "chrono_synchrono/agent/SynAgentFactory.cpp"
#include "chrono_synchrono/utils/SynLog.cpp"
#include "chrono_synchrono/utils/SynDataPath.cpp"
#include "chrono_synchrono/SynChronoManager.cpp"
#undef private
#undef protected
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/core/ChDataPath.h"
using namespace chrono;
using namespace chrono::synchrono;
namespace FB = SynFlatBuffers;

static std::array<std::ostringstream, ranks::COUNT> rows;
static std::ofstream text("synchrono-exchange.txt"), schema("synchrono-schema.txt");

static std::string row_of(std::initializer_list<double> v) {
    std::ostringstream s;
    s << std::setprecision(17);
    for (double x : v)
        s << ',' << x;
    return s.str();
}

// The same doubles in each language: no sine.
static SynPose pose(double s) {
    return SynPose(ChVector3d(3 * s - 1, 0.5 * s * s, 1.25 + 0.1 * s), ChQuaternion<>(0.5, 0.5, -0.5, 0.5));
}

// The messages of a kind: 0 wheeled, 1 tracked, 2 copter.
static std::shared_ptr<SynMessage> description(int kind, AgentKey key, int parts = 4) {
    if (kind == 0) {
        auto d = chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(key);
        d->SetVisualizationFiles("hmmwv/hmmwv_chassis.obj", "hmmwv/hmmwv_rim.obj", "hmmwv/hmmwv_tire_left.obj");
        d->SetNumWheels(parts);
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
    d->SetNumProps(parts);
    return d;
}
static std::shared_ptr<SynMessage> state(int kind, AgentKey key, double t) {
    if (kind == 0) {
        auto m = chrono_types::make_shared<SynWheeledVehicleStateMessage>(key, AgentKey());
        m->SetState(t, pose(t), {pose(t + 1), pose(t + 2)});
        return m;
    }
    if (kind == 1) {
        auto m = chrono_types::make_shared<SynTrackedVehicleStateMessage>(key);
        m->SetState(t, pose(t), {pose(t + 1)}, {pose(t + 2)}, {}, {pose(t + 3)});
        return m;
    }
    auto m = chrono_types::make_shared<SynCopterStateMessage>(key);
    m->SetState(t, pose(t), {pose(t + 1)});
    return m;
}

// An agent of a node that records what the manager calls.
struct Probe : SynAgent {
    Probe(int rank, int kind) : rank(rank), kind(kind) {
        SetProcessMessageCallback([this](std::shared_ptr<SynMessage> m) {
            ++processed;
            log << this->rank << ",5"
                             << row_of({double(step), double(GetID()), double(m->GetSourceKey().GetNodeID()),
                                        double(m->GetSourceKey().GetAgentID()), time_of(m), double(m->GetMessageType())})
                             << '\n';
        });
    }
    static double time_of(const std::shared_ptr<SynMessage>& m) {
        if (auto s = std::dynamic_pointer_cast<SynWheeledVehicleStateMessage>(m))
            return s->time;
        if (auto s = std::dynamic_pointer_cast<SynTrackedVehicleStateMessage>(m))
            return s->time;  // 0 of the constructor: the decoder does not read the time
        if (auto s = std::dynamic_pointer_cast<SynCopterStateMessage>(m))
            return s->time;
        return -1;
    }
    void InitializeZombie(ChSystem*) override {}
    void SynchronizeZombie(std::shared_ptr<SynMessage>) override {}
    void Update() override { ++updates; }
    void GatherMessages(SynMessageList& list) override { list.push_back(state(kind, GetKey(), 0.5 * updates)); }
    void GatherDescriptionMessages(SynMessageList& list) override { list.push_back(description(kind, GetKey())); }
    void RegisterZombie(std::shared_ptr<SynAgent> z) override {
        log << rank << ",6"
            << row_of({double(GetID()), double(z->GetKey().GetNodeID()), double(z->GetKey().GetAgentID())})
            << '\n';
    }
    int rank, kind, step = 0, updates = 0, processed = 0;
    std::ostringstream log;  // the manager visits its agents in the order of their addresses
};

static int bodies(const std::shared_ptr<SynAgent>& z) {
    if (auto w = std::dynamic_pointer_cast<SynWheeledVehicleAgent>(z))
        return 1 + int(w->m_wheel_list.size());
    if (auto t = std::dynamic_pointer_cast<SynTrackedVehicleAgent>(z))
        return 1 + int(t->m_track_shoe_list.size() + t->m_sprocket_list.size() + t->m_idler_list.size() +
                       t->m_road_wheel_list.size());
    if (auto c = std::dynamic_pointer_cast<SynCopterAgent>(z))
        return 1 + int(c->m_prop_list.size());
    return 0;
}

// The base class: SynMPICommunicator leaves out the flag of SynCommunicator::Initialize.
struct Plain : SynCommunicator {
    void Synchronize() override {}
    void Barrier() override {}
};

static std::atomic<int> arrivals{0};

static void node(int rank) {
    ranks::rank = rank;
    auto& out = rows[rank];
    auto communicator = std::make_shared<SynMPICommunicator>(0, nullptr);
    out << rank << ",9" << row_of({double(communicator->GetRank()), double(communicator->GetNumRanks())}) << '\n';
    Plain plain;
    out << rank << ",12" << row_of({double(plain.m_initialized)});
    plain.Initialize();
    out << row_of({double(plain.m_initialized)}) << '\n';
    // A barrier: every rank has arrived when any rank leaves it.
    std::this_thread::sleep_for(std::chrono::milliseconds(20 * rank));
    ++arrivals;
    communicator->Barrier();
    out << rank << ",10" << row_of({double(arrivals.load())}) << '\n';
    communicator->Barrier();

    SynChronoManager manager(rank, ranks::COUNT);
    ChSystemNSC sys;
    {
        SynChronoManager alone(rank, ranks::COUNT);
        bool result = alone.Initialize(&sys);
        alone.Synchronize(0);
        out << rank << ",8" << row_of({double(result), double(alone.IsOk())}) << '\n';
    }
    const std::vector<std::vector<int>> kinds{{0}, {1, 2}, {2}};
    std::vector<std::shared_ptr<Probe>> agents;
    for (int kind : kinds[rank]) {
        agents.push_back(std::make_shared<Probe>(rank, kind));
        bool result = manager.AddAgent(agents.back());
        auto key = agents.back()->GetKey();
        out << rank << ",1" << row_of({double(result), double(key.GetNodeID()), double(key.GetAgentID())}) << '\n';
    }
    if (rank == 2) {
        // A zombie with six wheels for the vehicle of rank 0, before its description (four wheels) comes.
        auto z = SynAgentFactory::CreateAgent(description(0, AgentKey(0, 1), 6));
        out << rank << ",11" << row_of({double(manager.AddZombie(z, AgentKey(0, 1)))}) << '\n';
    }
    auto flush = [&] {
        for (auto& a : agents) {
            out << a->log.str();
            a->log.str("");
        }
    };
    manager.SetCommunicator(communicator);
    bool result = manager.Initialize(&sys);
    flush();
    auto count = [&] {
        int n = 0;
        for (auto& z : manager.GetZombies())
            n += z.second != nullptr;
        return double(n);
    };
    out << rank << ",2"
        << row_of({double(result), count(), double(manager.GetAgents().size()), double(communicator->m_initialized)})
        << '\n';
    for (auto& [key, z] : manager.GetZombies())
        out << rank << ",3" << row_of({double(key.GetNodeID()), double(key.GetAgentID()), double(bodies(z))}) << '\n';
    out << rank << ",7" << row_of({0, double(manager.AddAgent(std::make_shared<Probe>(rank, 0)))}) << '\n';
    out << rank << ",7" << row_of({1, double(manager.AddZombie(std::make_shared<Probe>(rank, 0), AgentKey(8, 8)))})
        << '\n';
    out << rank << ",7" << row_of({2, double(manager.SetCommunicator(communicator))}) << '\n';

    int step = 0;
    auto synchronize = [&](double t) {
        ++step;
        for (auto& a : agents) {
            a->step = step;
            a->processed = 0;
        }
        manager.Synchronize(t);
        flush();
        out << rank << ",4"
            << row_of({t, double(agents[0]->updates), double(manager.IsOk()), manager.m_next_sync, count(),
                       double(agents[0]->processed)})
            << '\n';
    };
    synchronize(0);
    synchronize(0.005);
    synchronize(0.01);
    manager.SetHeartbeat(0.02);
    if (rank == 1) {
        // Messages of this node: from a known zombie, from an unknown source, and a simulation message that goes on.
        SynMessageList list{state(0, AgentKey(0, 1), 77), state(2, AgentKey(9, 9), 78),
                            std::make_shared<SynSimulationMessage>(AgentKey(), AgentKey(), false)};
        for (auto& m : list)
            m->SetMessageType(std::dynamic_pointer_cast<SynSimulationMessage>(m) ? FB::Type_Simulation_State
                                                                                 : FB::Type_Agent_State);
        communicator->AddIncomingMessages(list);
    }
    synchronize(0.05);
    synchronize(0.051);
    synchronize(0.06);
    if (rank == 2) {
        manager.QuitSimulation();
        manager.QuitSimulation();
        out << rank << ",4"
            << row_of({-1, double(agents[0]->updates), double(manager.IsOk()), manager.m_next_sync, count(), 0}) << '\n';
    } else {
        synchronize(0.08);
    }
}

// ------------------------------------------------------------------ Update

static ChFrameMoving<> motion(double s) {
    ChQuaternion<> q;
    q.SetFromAngleAxis(0.7 + 1.3 * s, ChVector3d(1, 2, -2) / 3.0);
    ChFrameMoving<> f({s, -2 * s, 0.5 + s * s}, q);
    f.SetPosDt({3 - s, s, 0.25});
    f.SetPosDt2({0.5, -s, 2 * s});
    f.SetAngVelParent({s, 4 - s, -0.5});
    f.SetAngAccParent({-1, 2 * s, 0.75});
    return f;
}
static std::string motion_text(const ChFrameMoving<>& f) {
    auto p = f.GetPos(), v = f.GetPosDt(), w = f.GetAngVelParent(), a = f.GetPosDt2(), b = f.GetAngAccParent();
    auto q = f.GetRot();
    return row_of({p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z(), a.x(),
                   a.y(), a.z(), b.x(), b.y(), b.z()});
}
static std::string pose_text(SynPose& pose) {
    auto& f = pose.GetFrame();
    auto p = f.GetPos(), v = f.GetPosDt(), a = f.GetPosDt2();
    auto q = f.GetRot(), d = f.GetRotDt(), e = f.GetRotDt2();
    return row_of({p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), d.e0(), d.e1(), d.e2(),
                   d.e3(), a.x(), a.y(), a.z(), e.e0(), e.e1(), e.e2(), e.e3()});
}

struct Rim : vehicle::ChWheel {
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 1; }
    const ChVector3d& GetWheelInertia() const override { static ChVector3d i(1, 1, 1); return i; }
};
struct Shell : vehicle::ChChassis {
    Shell() : ChChassis("shell") {}
    std::string GetTemplateName() const override { return ""; }
    ChCoordsys<> GetLocalDriverCoordsys() const override { return {}; }
    double GetBodyMass() const override { return 1; }
    ChFrame<> GetBodyCOMFrame() const override { return {}; }
    ChMatrix33<> GetBodyInertia() const override { return ChMatrix33<>(1); }
    void OnInitialize(vehicle::ChVehicle*, const ChCoordsys<>&, double, int) override {}
    void EnableCollision(bool) override {}
};
struct Vehicle : vehicle::ChWheeledVehicle {
    Vehicle(ChSystem* s) : ChWheeledVehicle("vehicle", s) {}
    std::string GetTemplateName() const override { return ""; }
    unsigned int GetNumberAxles() const override { return 2; }
    double GetWheelbase() const override { return 1; }
    double GetMinTurningRadius() const override { return 1; }
    double GetMaxSteeringAngle() const override { return 1; }
    void Initialize(const ChCoordsys<>&, double) override {}
};

static void update(int index, const std::vector<int>& axles) {
    ChSystemNSC sys;
    sys.SetChTime(0.125 + index);
    auto* car = new Vehicle(&sys);  // kept: its parts have no complete destructor here
    auto shell = std::make_shared<Shell>();
    auto body = chrono_types::make_shared<ChBodyAuxRef>();
    body->SetFrameCOMToRef(ChFrame<>(ChVector3d(0.3, -0.1, 0.2), QuatFromAngleX(0.4)));
    body->SetFrameRefToAbs(motion(index + 0.5));
    // SetFrameRefToAbs keeps the pose only: move the centre of mass as the reference frame asks.
    ChFrameMoving<> com = motion(index + 0.5) * ChFrameMoving<>(body->GetFrameCOMToRef());
    body->SetCoordsys(com.GetCoordsys());
    body->SetCoordsysDt(com.GetCoordsysDt());
    body->SetCoordsysDt2(com.GetCoordsysDt2());
    body->Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
    shell->m_body = body;
    car->m_chassis = shell;
    std::vector<std::shared_ptr<Rim>> wheels;
    for (int n : axles) {
        auto axle = std::make_shared<vehicle::ChAxle>();
        for (int k = 0; k < n; ++k) {
            auto rim = std::make_shared<Rim>();
            rim->m_spindle = chrono_types::make_shared<vehicle::ChSpindle>();
            auto f = motion(index + 1 + 0.25 * wheels.size());
            rim->m_spindle->SetCoordsys(f.GetCoordsys());
            rim->m_spindle->SetCoordsysDt(f.GetCoordsysDt());
            rim->m_spindle->SetCoordsysDt2(f.GetCoordsysDt2());
            rim->m_offset = (wheels.size() % 2 ? -0.05 : 0.05) * (1 + wheels.size());
            axle->m_wheels.push_back(rim);
            wheels.push_back(rim);
        }
        car->m_axles.push_back(axle);
    }
    auto* agent = new SynWheeledVehicleAgent();
    agent->m_vehicle = car;
    agent->Update();
    auto& state = *agent->m_state;
    rows[0] << "0,20" << row_of({double(index), state.time, double(state.wheels.size())})
            << motion_text(body->GetFrameRefToAbs()) << pose_text(state.chassis) << '\n';
    for (size_t k = 0; k < wheels.size(); ++k)
        rows[0] << "0,21" << row_of({double(index), double(k), wheels[k]->m_offset})
                << motion_text(wheels[k]->m_spindle->GetFrameRefToAbs()) << pose_text(state.wheels[k]) << '\n';
}

// ------------------------------------------------------------------ schema

static std::string hex(const uint8_t* p, size_t n) {
    std::ostringstream s;
    for (size_t i = 0; i < n; ++i)
        s << std::hex << std::setw(2) << std::setfill('0') << int(p[i]);
    return s.str();
}
static std::string hex(const std::vector<uint8_t>& b) { return hex(b.data(), b.size()); }

static char verdict(const std::vector<uint8_t>& b, bool sized) {
    flatbuffers::Verifier v(b.data(), b.size());
    return (sized ? FB::VerifySizePrefixedBufferBuffer(v) : FB::VerifyBufferBuffer(v)) ? '1' : '0';
}

static void buffer(const std::string& name, const SynMessageList& list) {
    for (bool sized : {true, false}) {
        SynFlatBuffersManager manager;
        manager.Reset();
        for (auto& m : list)
            manager.AddMessage(m);
        manager.Finish(sized);
        auto bytes = manager.ToMessageBuffer();
        std::string cut, flip, bump;
        for (size_t n = 0; n < bytes.size(); ++n) {
            auto b = std::vector<uint8_t>(bytes.begin(), bytes.begin() + n);
            // The size in front follows the length, so that the check goes on to the tables.
            if (sized && n >= 4) {
                uint32_t size = uint32_t(n - 4);
                std::memcpy(b.data(), &size, 4);
            }
            cut += verdict(b, sized);
        }
        for (size_t n = 0; n < bytes.size(); ++n) {
            auto b = bytes;
            b[n] ^= 0xff;
            flip += verdict(b, sized);
            b = bytes;
            ++b[n];
            bump += verdict(b, sized);
        }
        if (verdict(bytes, sized) != '1')
            throw std::runtime_error("a buffer of the library fails its own check");
        if (sized == false) {
            // GetBuffer: the root of the plain buffer is the list of the messages.
            if (FB::GetBuffer(bytes.data())->buffer()->size() != list.size())
                throw std::runtime_error("GetBuffer");
        }
        schema << "buffer\t" << sized << '\t' << name << '\t' << hex(bytes) << '\t' << cut << '\t' << flip << '\t' << bump
               << '\n';
    }
}

// An Agent State (or Description) that holds the union type `type`, and what the accessor of that type reads:
// a time, or the count of a description (0 for the table without fields).
static void agent_union(bool described, int type) {
    using namespace SynFlatBuffers;
    flatbuffers::FlatBufferBuilder b;
    auto p = pose(0.5 + type).ToFlatBuffers(b);
    std::vector<flatbuffers::Offset<Pose>> none;
    flatbuffers::Offset<void> body;
    auto s = [&](const char* t) { return b.CreateString(t); };
    FB::AgentKey key(3, type), all(-1, -1);
    switch (type) {
        case 1: body = Agent::WheeledVehicle::CreateStateDirect(b, 1.5, p, &none).Union(); break;
        case 2: { auto x = s("a"), y = s("b"), z = s("c");
                  body = Agent::WheeledVehicle::CreateDescription(b, x, y, z, 6).Union(); break; }
        case 3: body = Agent::TrackedVehicle::CreateStateDirect(b, 2.5, p, &none, &none, &none, &none).Union(); break;
        case 4: { auto x = s("d");
                  body = Agent::TrackedVehicle::CreateDescription(b, x, x, x, x, x, x, x, x, 9, 2, 3, 4).Union(); break; }
        case 5: { std::vector<flatbuffers::Offset<MAP::intersection>> maps;
                  std::vector<flatbuffers::Offset<SPAT::Lane>> lanes;
                  auto map = CreateMessage(b, Type_MAP_State, MAP::CreateStateDirect(b, 3.5, &maps).Union(), &key, &all);
                  auto spat = CreateMessage(b, Type_SPAT_State, SPAT::CreateStateDirect(b, 4.5, &lanes).Union(), &key, &all);
                  body = Agent::Environment::CreateState(b, map, spat).Union(); break; }
        case 6: body = Agent::Environment::CreateDescription(b).Union(); break;
        case 7: body = Agent::Copter::CreateStateDirect(b, 5.5, p, &none).Union(); break;
        default: { auto x = s("e"), y = s("f"); body = Agent::Copter::CreateDescription(b, x, y, 8).Union(); }
    }
    auto kind = static_cast<Agent::Type>(type);
    flatbuffers::Offset<void> agent;
    if (described) {
        auto json = s("");
        agent = Agent::CreateDescription(b, kind, body, json).Union();
    } else {
        agent = Agent::CreateState(b, kind, body).Union();
    }
    auto message = CreateMessage(b, described ? Type_Agent_Description : Type_Agent_State, agent, &key, &all);
    std::vector<flatbuffers::Offset<Message>> list{message};
    b.FinishSizePrefixed(CreateBufferDirect(b, &list));
    auto* m = flatbuffers::GetSizePrefixedRoot<Buffer>(b.GetBufferPointer())->buffer()->Get(0);
    double value = -1;
    int found = 0;
    // The named accessor and the template accessor give the same table, and every other accessor gives null.
#define READ(T, NAME, VALUE)                                                                                          \
    {                                                                                                                 \
        auto* t = described ? m->message_as_Agent_Description()->description_as_##NAME()                              \
                            : m->message_as_Agent_State()->message_as_##NAME();                                       \
        auto* u = described ? m->message_as_Agent_Description()->description_as<Agent::T>()                           \
                            : m->message_as_Agent_State()->message_as<Agent::T>();                                    \
        if (t != u)                                                                                                   \
            throw std::runtime_error("accessors differ");                                                             \
        if (t) {                                                                                                      \
            ++found;                                                                                                  \
            value = VALUE;                                                                                            \
        }                                                                                                             \
    }
    READ(WheeledVehicle::State, WheeledVehicle_State, t->time())
    READ(WheeledVehicle::Description, WheeledVehicle_Description, t->num_wheels())
    READ(TrackedVehicle::State, TrackedVehicle_State, t->time())
    READ(TrackedVehicle::Description, TrackedVehicle_Description, t->num_track_shoes())
    READ(Environment::State, Environment_State, t->map()->message_as_MAP_State()->time())
    READ(Environment::Description, Environment_Description, 0)
    READ(Copter::State, Copter_State, t->time())
    READ(Copter::Description, Copter_Description, t->num_props())
    if (found != 1)
        throw std::runtime_error("one accessor must read the union");
    schema << "union\t" << described << '\t' << type << '\t' << hex(b.GetBufferPointer(), b.GetSize()) << '\t' << value
           << '\n';
}

// VerifyTypeVector: `types` beside tables that are Simulation states (one byte field), or a table with a bad field.
template <typename Verify>
static void type_vector(const char* name, Verify verify, const std::vector<uint8_t>& types, int values, bool bad, int absent) {
    flatbuffers::FlatBufferBuilder b;
    std::vector<flatbuffers::Offset<void>> tables;
    for (int i = 0; i < values; ++i) {
        // Field 4 at an offset past the buffer when `bad` (the vtable is changed below).
        tables.push_back(FB::Simulation::CreateState(b, true).Union());
    }
    auto v = b.CreateVector(tables);
    auto t = b.CreateVector(types);
    auto start = b.StartTable();
    if (!(absent & 1))
        b.AddOffset(4, t);
    if (!(absent & 2))
        b.AddOffset(6, v);
    flatbuffers::Offset<flatbuffers::Table> root(b.EndTable(start));
    b.FinishSizePrefixed(root);
    std::vector<uint8_t> bytes(b.GetBufferPointer(), b.GetBufferPointer() + b.GetSize());
    auto* r = flatbuffers::GetSizePrefixedRoot<flatbuffers::Table>(bytes.data());
    auto* vv = r->GetPointer<const flatbuffers::Vector<flatbuffers::Offset<void>>*>(6);
    auto* tt = r->GetPointer<const flatbuffers::Vector<uint8_t>*>(4);
    if (bad) {
        auto* table = reinterpret_cast<const uint8_t*>(vv->Get(0));
        size_t at = table - bytes.data();
        int32_t distance;
        std::memcpy(&distance, table, 4);
        uint16_t off = 0x7ff0;
        std::memcpy(bytes.data() + at - distance + 4, &off, 2);
    }
    flatbuffers::Verifier check(bytes.data(), bytes.size());
    schema << "types\t" << name << '\t' << hex(bytes) << '\t' << verify(check, vv, tt) << '\n';
}

template <typename Values, typename Names, typename Name>
static void enumeration(const char* name, const Values& values, Names names, Name name_of, int low, int high) {
    text << "enum\t" << name << '\t' << low << '\t' << high << '\t';
    int k = 0;
    for (auto v : values)
        text << (k++ ? "," : "") << int(v);
    text << '\t';
    for (k = 0; names[k]; ++k)
        text << (k ? "," : "") << names[k];
    text << '\t';
    for (k = 0; names[k]; ++k)
        text << (k ? "," : "") << name_of(k);
    text << "\t[" << name_of(-1) << name_of(high + 1) << "]\n";
}

int main() {
    std::cout.setstate(std::ios::badbit);  // the warnings of SynLog
    SetChronoDataPath(std::string(CHRONO_DATA) + "/");
    vehicle::SetVehicleDataPath(std::string(CHRONO_DATA) + "/vehicle/");

    std::vector<std::thread> threads;
    for (int r = 0; r < ranks::COUNT; ++r)
        threads.emplace_back([r] {
            node(r);
            // After the communicator is gone, so that MPI_Finalize is there.
            for (auto& call : ranks::calls) {
                rows[r] << r << ",13";
                for (double x : call)
                    rows[r] << row_of({x});
                rows[r] << '\n';
            }
        });
    for (auto& t : threads)
        t.join();
    update(0, {2, 2});
    update(1, {2, 4, 4});
    update(2, {});
    std::ofstream csv("synchrono-exchange.csv");
    for (auto& r : rows)
        csv << r.str();

    // PrintStepStatistics of a manager with given timers.
    for (auto [last, total] : std::vector<std::pair<std::array<double, 4>, std::array<double, 4>>>{
             {{0, 0, 0, 0}, {0, 0, 0, 0}},
             {{0.001, 0.25, 1.0 / 3, 1e-9}, {12, 0.1 + 0.2, 1234567.125, 1e-7}}}) {
        SynChronoManager m(0, 1);
        ChTimer* timers[] = {&m.m_timer_update, &m.m_timer_msg_gather, &m.m_timer_communication, &m.m_timer_msg_process};
        double* sums[] = {&m.m_time_update, &m.m_time_msg_gather, &m.m_time_communication, &m.m_time_msg_process};
        std::ostringstream s;
        text << std::setprecision(17) << "statistics";
        for (int k = 0; k < 4; ++k) {
            timers[k]->m_total = std::chrono::duration<double>(last[k]);
            *sums[k] = total[k];
            text << '\t' << last[k] << '\t' << total[k];
        }
        m.PrintStepStatistics(s);
        auto t = s.str();
        std::replace(t.begin(), t.end(), '\n', '|');
        text << '\t' << t << '\n';
    }
    auto path = [&](const char* file) {
        text << "path\t" << GetSynchronoDataPath() << '\t' << file << '\t' << GetSynchronoDataFile(file) << '\n';
    };
    path("maps/town.json");
    SetSynchronoDataPath("assets");
    path("a.obj");
    SetSynchronoDataPath("");
    path("../b c.obj");

    enumeration("message", FB::EnumValuesType(), FB::EnumNamesType(), [](int v) { return FB::EnumNameType(FB::Type(v)); },
                FB::Type_MIN, FB::Type_MAX);
    enumeration("agent", FB::Agent::EnumValuesType(), FB::Agent::EnumNamesType(),
                [](int v) { return FB::Agent::EnumNameType(FB::Agent::Type(v)); }, FB::Agent::Type_MIN, FB::Agent::Type_MAX);
    enumeration("terrain", FB::Terrain::EnumValuesType(), FB::Terrain::EnumNamesType(),
                [](int v) { return FB::Terrain::EnumNameType(FB::Terrain::Type(v)); }, FB::Terrain::Type_MIN,
                FB::Terrain::Type_MAX);
    enumeration("color", FB::SPAT::EnumValuesColor(), FB::SPAT::EnumNamesColor(),
                [](int v) { return FB::SPAT::EnumNameColor(FB::SPAT::Color(v)); }, FB::SPAT::Color_MIN, FB::SPAT::Color_MAX);
#define TRAIT(NAME, T)                                                                                            \
    text << "trait\t" << NAME << '\t' << int(FB::TypeTraits<T>::enum_value) << '\t'                               \
         << int(FB::Agent::TypeTraits<T>::enum_value) << '\t' << int(FB::Terrain::TypeTraits<T>::enum_value) << '\n';
    TRAIT("wheeled_state", FB::Agent::WheeledVehicle::State)
    TRAIT("wheeled_description", FB::Agent::WheeledVehicle::Description)
    TRAIT("tracked_state", FB::Agent::TrackedVehicle::State)
    TRAIT("tracked_description", FB::Agent::TrackedVehicle::Description)
    TRAIT("copter_state", FB::Agent::Copter::State)
    TRAIT("copter_description", FB::Agent::Copter::Description)
    TRAIT("environment", FB::Agent::Environment::State)
    TRAIT("environment_description", FB::Agent::Environment::Description)
    TRAIT("scm", FB::Terrain::SCM::State)
    TRAIT("spat", FB::SPAT::State)
    TRAIT("map", FB::MAP::State)
    TRAIT("approach", FB::Approach::State)
    TRAIT("simulation", FB::Simulation::State)
    FB::AgentKey zero;
    FB::Terrain::SCM::NodeLevel level;
    text << "zero\t" << hex(reinterpret_cast<const uint8_t*>(&zero), sizeof(zero)) << '\t'
         << hex(reinterpret_cast<const uint8_t*>(&level), sizeof(level)) << '\n';

    AgentKey key(2, 5);
    buffer("wheeled_state", {state(0, key, 0.5)});
    buffer("wheeled_description", {description(0, key)});
    buffer("tracked_state", {state(1, key, 1.5)});
    buffer("tracked_description", {description(1, key)});
    buffer("copter_state", {state(2, key, 2.5)});
    buffer("copter_description", {description(2, key)});
    auto spat = std::make_shared<SynSPATMessage>(key, AgentKey());
    spat->time = 3;
    spat->SetColor(1, 2, 3, LaneColor::RED);
    spat->lanes.emplace_back(1, 2, 3, LaneColor::YELLOW);
    auto map = std::make_shared<SynMAPMessage>(key, AgentKey());
    map->time = 4;
    map->AddLane(0, 0, ApproachLane(3.5, {ChVector3d(1, 2, 3), ChVector3d(4, 5, 6)}));
    buffer("spat", {spat});
    buffer("map", {map});
    auto scm = std::make_shared<SynSCMMessage>(key, AgentKey());
    scm->time = 5;
    scm->modified_nodes = {{ChVector2i(1, -2), 0.25}, {ChVector2i(3, 4), -0.5}};
    buffer("scm", {scm});
    auto approach = std::make_shared<SynApproachMessage>(key, AgentKey());
    approach->time = 6;
    approach->lanes.emplace_back(2.5, std::vector<ChVector3d>{ChVector3d(7, 8, 9)});
    buffer("approach", {approach});
    auto environment = std::make_shared<SynEnvironmentMessage>(key, AgentKey());
    buffer("environment", {environment});
    buffer("simulation", {std::make_shared<SynSimulationMessage>(key, AgentKey(), true)});
    buffer("empty", {});
    buffer("two", {std::make_shared<SynSimulationMessage>(key, AgentKey(), false), state(2, AgentKey(7, 8), 9)});
    for (int described : {0, 1})
        for (int type = 1; type <= 8; ++type)
            agent_union(described, type);
    auto message = [](auto&... a) { return FB::VerifyTypeVector(a...); };
    auto agent = [](auto&... a) { return FB::Agent::VerifyTypeVector(a...); };
    auto terrain = [](auto&... a) { return FB::Terrain::VerifyTypeVector(a...); };
    auto cases = [&](const char* name, auto verify, uint8_t type) {
        type_vector(name, verify, {type, 0}, 2, false, 0);
        type_vector(name, verify, {type, 0}, 2, true, 0);   // the first table fails
        type_vector(name, verify, {0, type}, 2, true, 0);   // tables share the changed vtable
        type_vector(name, verify, {0, 200}, 2, true, 0);    // NONE and an unknown type are not read
        type_vector(name, verify, {type}, 2, false, 0);     // counts differ
        type_vector(name, verify, {type}, 1, false, 1);     // no types
        type_vector(name, verify, {type}, 1, false, 2);     // no values
        type_vector(name, verify, {type}, 1, false, 3);     // neither
        type_vector(name, verify, {}, 0, false, 0);
    };
    cases("message", message, FB::Type_Simulation_State);
    cases("agent", agent, FB::Agent::Type_Copter_Description);
    cases("terrain", terrain, FB::Terrain::Type_SCM_State);
    text.close();
    schema.close();
    csv.close();
    std::_Exit(csv && text && schema ? 0 : 1);
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG -pthread \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -DCHRONO_DATA="\"$root/data\"" \
    -I"$tmp" -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" \
    -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" "$tmp/reference.cpp" \
    "$root/src/chrono_vehicle/ChVehicleDataPath.cpp" "$root/src/chrono_vehicle/ChPart.cpp" \
    "$root/src/chrono_vehicle/ChVehicle.cpp" "$root/src/chrono_vehicle/ChChassis.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" "$root/src/chrono_vehicle/ChSubsysDefs.cpp" \
    "$root/src/chrono_vehicle/wheeled_vehicle/ChWheeledVehicle.cpp" \
    "$root/src/chrono_vehicle/wheeled_vehicle/ChWheel.cpp" "$root/src/chrono_vehicle/wheeled_vehicle/ChAxle.cpp" \
    "$root/src/chrono_vehicle/wheeled_vehicle/ChSpindle.cpp" \
    -L"$lib" -Wl,-rpath,"$lib" -lChrono_core -Wl,--unresolved-symbols=ignore-all -o "$tmp/reference"
"$tmp/reference"
