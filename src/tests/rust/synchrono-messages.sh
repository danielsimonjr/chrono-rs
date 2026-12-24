#!/usr/bin/env bash
# Usage: bash synchrono-messages.sh BUILD OUT [FLATBUFFERS_INCLUDE_DIR]
# Every SynMessage class (wheeled, tracked, copter, SCM, SPAT, MAP with approaches,
# environment, simulation) through the real SynFlatBuffersManager and
# SynMessageFactory, without MPI, DDS or a vehicle model. Needs C++20 and the
# pinned FlatBuffers headers (third argument or src/chrono_thirdparty/flatbuffers/include).
# synchrono-messages.hex: "case hex" per line, the size-prefixed buffer that the C++
# manager wrote (after Reset, as the communicators use it).
# synchrono-messages.csv: case,index,kind,tokens of every message that the C++ factory
# decoded from that buffer ("error" when it throws). Tokens are listed in dump().
# synchrono-manager.hex: "case size hex" per line ("-" for no bytes), GetSize and
# ToMessageBuffer of one SynFlatBuffersManager: constructed, after Reset, two
# messages added (not finished), then finished with and without the size prefix, the same without Reset
# after the constructor, and a second Finish without Reset; then the buffers of a
# wheeled and a tracked description filled by SetZombieVisualizationFilesFromJSON
# from the vehicle files below.
# synchrono-message-types.txt: "case type..." per case of synchrono-messages.hex,
# GetMessageType of every message the factory decoded ("error" when it throws).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
inc=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
fb=${3:-${FLATBUFFERS_INCLUDE_DIR:-$root/src/chrono_thirdparty/flatbuffers/include}}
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
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;
using namespace chrono::synchrono;

static double g_tracked_time = 0;  // SynTrackedVehicleStateMessage never reads time back

SynPose make_pose(double s) {
    ChQuaternion<> q;
    q.SetFromAngleAxis(0.3 + 0.1 * s, ChVector3d(1, 2, 2) / 3.0);
    ChFrameMoving<> f(ChVector3d(1.5 * s, -2.25 + s, 0.5 / (1 + s)), q);
    f.SetPosDt({s, -s, 2 * s + 0.125});
    f.SetRotDt({0.01 * s, -0.02, 0.03 * s, 0.5});
    f.SetPosDt2({0.5, s * s, -0.25});
    f.SetRotDt2({-0.1, 0.2 * s, 0.3, -0.4 * s});
    return SynPose(f);
}

std::vector<SynPose> poses(int n, double s) {
    std::vector<SynPose> v;
    for (int i = 0; i < n; ++i)
        v.push_back(make_pose(s + i));
    return v;
}

void put(std::ostream& os, const ChVector3d& v) { os << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void put(std::ostream& os, const ChQuaternion<>& q) { os << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
void put(std::ostream& os, SynPose p) {
    auto& f = p.GetFrame();
    put(os, f.GetPos()); put(os, f.GetRot()); put(os, f.GetPosDt()); put(os, f.GetRotDt());
    put(os, f.GetPosDt2()); put(os, f.GetRotDt2());
}
void put(std::ostream& os, const std::vector<SynPose>& v) { for (auto& p : v) put(os, p); }
void put(std::ostream& os, const AgentKey& k) { os << ',' << k.GetNodeID() << ',' << k.GetAgentID(); }
void put(std::ostream& os, const std::vector<IntersectionLane>& lanes, double time) {
    os << ',' << time << ',' << lanes.size();
    for (auto& l : lanes) os << ',' << l.intersection << ',' << l.approach << ',' << l.lane << ',' << int(l.color);
}
void put(std::ostream& os, const std::vector<Intersection>& list, double time) {
    os << ',' << time << ',' << list.size();
    for (auto& i : list) {
        os << ',' << i.approaches.size();
        for (auto& a : i.approaches) {
            os << ',' << a->time << ',' << a->lanes.size();
            for (auto& l : a->lanes) {
                os << ',' << l.width << ',' << l.controlPoints.size();
                for (auto& p : l.controlPoints) put(os, p);
            }
        }
    }
}

void dump(std::ostream& os, const std::string& name, int index, std::shared_ptr<SynMessage> m) {
    os << name << ',' << index << ',';
    auto head = [&](const char* kind) {
        os << kind;
        put(os, m->GetSourceKey());
        put(os, m->GetDestinationKey());
    };
    if (auto w = std::dynamic_pointer_cast<SynWheeledVehicleStateMessage>(m)) {
        head("wheeled_state");
        os << ',' << w->time << ',' << w->wheels.size();
        put(os, w->chassis); put(os, w->wheels);
    } else if (auto t = std::dynamic_pointer_cast<SynTrackedVehicleStateMessage>(m)) {
        head("tracked_state");
        os << ',' << g_tracked_time << ',' << t->track_shoes.size() << ',' << t->sprockets.size() << ','
           << t->idlers.size() << ',' << t->road_wheels.size();
        put(os, t->chassis); put(os, t->track_shoes); put(os, t->sprockets); put(os, t->idlers);
        put(os, t->road_wheels);
    } else if (auto c = std::dynamic_pointer_cast<SynCopterStateMessage>(m)) {
        head("copter_state");
        os << ',' << c->time << ',' << c->props.size();
        put(os, c->chassis); put(os, c->props);
    } else if (auto d = std::dynamic_pointer_cast<SynWheeledVehicleDescriptionMessage>(m)) {
        head("wheeled_description");
        os << ',' << d->json << ',' << d->chassis_vis_file << ',' << d->wheel_vis_file << ',' << d->tire_vis_file
           << ',' << d->num_wheels;
    } else if (auto d = std::dynamic_pointer_cast<SynTrackedVehicleDescriptionMessage>(m)) {
        head("tracked_description");
        os << ',' << d->json << ',' << d->chassis_vis_file << ',' << d->track_shoe_vis_file << ','
           << d->left_sprocket_vis_file << ',' << d->right_sprocket_vis_file << ',' << d->left_idler_vis_file << ','
           << d->right_idler_vis_file << ',' << d->left_road_wheel_vis_file << ',' << d->right_road_wheel_vis_file
           << ',' << d->num_track_shoes << ',' << d->num_sprockets << ',' << d->num_idlers << ','
           << d->num_road_wheels;
    } else if (auto d = std::dynamic_pointer_cast<SynCopterDescriptionMessage>(m)) {
        head("copter_description");
        os << ',' << d->chassis_vis_file << ',' << d->propeller_vis_file << ',' << d->num_props;
    } else if (auto s = std::dynamic_pointer_cast<SynSCMMessage>(m)) {
        head("scm");
        os << ',' << s->time << ',' << s->modified_nodes.size();
        for (auto& n : s->modified_nodes) os << ',' << n.first.x() << ',' << n.first.y() << ',' << n.second;
    } else if (auto s = std::dynamic_pointer_cast<SynSPATMessage>(m)) {
        head("spat");
        put(os, s->lanes, s->time);
    } else if (auto s = std::dynamic_pointer_cast<SynMAPMessage>(m)) {
        head("map");
        put(os, s->intersections, s->time);
    } else if (auto e = std::dynamic_pointer_cast<SynEnvironmentMessage>(m)) {
        head("environment");
        put(os, e->map_message->GetSourceKey()); put(os, e->map_message->GetDestinationKey());
        put(os, e->map_message->intersections, e->map_message->time);
        put(os, e->spat_message->GetSourceKey()); put(os, e->spat_message->GetDestinationKey());
        put(os, e->spat_message->lanes, e->spat_message->time);
    } else if (auto s = std::dynamic_pointer_cast<SynSimulationMessage>(m)) {
        head("simulation");
        os << ',' << int(s->m_quit_sim);
    } else {
        os << "unknown";
    }
    os << '\n';
}

std::string hex(const std::vector<uint8_t>& bytes) {
    std::ostringstream s;
    for (auto b : bytes) s << std::hex << std::setw(2) << std::setfill('0') << int(b);
    return s.str();
}

std::ofstream hexfile, csvfile, typesfile;

void emit(const std::string& name, SynMessageList list, bool reset = true) {
    SynFlatBuffersManager manager;
    if (reset)
        manager.Reset();  // the constructor leaves a finished empty buffer behind
    for (auto& m : list) manager.AddMessage(m);
    manager.Finish();
    auto bytes = manager.ToMessageBuffer();
    hexfile << name << ' ' << hex(bytes) << '\n';
    try {
        std::vector<uint8_t> data = bytes;
        SynMessageList decoded;
        manager.ProcessBuffer(data, decoded);
        std::ostringstream os;
        os << std::setprecision(17);
        int i = 0;
        for (auto& m : decoded) dump(os, name, i++, m);
        if (decoded.empty()) os << name << ",0,empty\n";
        csvfile << os.str();
        typesfile << name;
        for (auto& m : decoded) typesfile << ' ' << int(m->GetMessageType());
        typesfile << '\n';
    } catch (const std::exception& e) {
        csvfile << name << ",0,error\n";
        typesfile << name << " error\n";
    }
}

int main() {
    hexfile.open("synchrono-messages.hex", std::ios::binary);
    csvfile.open("synchrono-messages.csv", std::ios::binary);
    typesfile.open("synchrono-message-types.txt", std::ios::binary);
    AgentKey a(1, 2), b(3, 1), all;

    auto wheeled = [&](double t, int n) {
        auto m = chrono_types::make_shared<SynWheeledVehicleStateMessage>(a, all);
        m->SetState(t, make_pose(0.5), poses(n, 1));
        return m;
    };
    emit("wheeled_state", {wheeled(0.75, 4)});
    emit("wheeled_state_time0_no_wheels", {wheeled(0, 0)});
    emit("wheeled_state_directed", {chrono_types::make_shared<SynWheeledVehicleStateMessage>(b, a)});

    auto wd = chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(a, all);
    wd->SetVisualizationFiles("chassis.obj", "wheel.obj", "tire.obj");
    wd->SetNumWheels(4);
    emit("wheeled_description_files", {wd});
    emit("wheeled_description_json", {chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(a, all, "vehicle/HMMWV.json")});
    emit("wheeled_description_empty", {chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(a, all)});

    auto tracked = [&](double t, int s, int sp, int id, int rw) {
        auto m = chrono_types::make_shared<SynTrackedVehicleStateMessage>(a, all);
        m->SetState(t, make_pose(0.25), poses(s, 1), poses(sp, 5), poses(id, 9), poses(rw, 13));
        m->time = t;  // SetState assigns time = time, so set the public member
        g_tracked_time = t;
        return m;
    };
    emit("tracked_state", {tracked(2.5, 3, 2, 2, 4)});
    emit("tracked_state_empty", {tracked(0, 0, 0, 0, 0)});

    auto td = chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(a, all);
    td->SetVisualizationFiles("c.obj", "shoe.obj", "ls.obj", "rs.obj", "li.obj", "ri.obj", "lw.obj", "rw.obj");
    td->SetNumAssemblyComponents(46, 2, 2, 10);
    emit("tracked_description_files", {td});
    emit("tracked_description_json", {chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(a, all, "vehicle/M113.json")});

    auto cs = chrono_types::make_shared<SynCopterStateMessage>(a, all);
    cs->SetState(1.5, make_pose(2), poses(4, 3));
    emit("copter_state", {cs});
    auto cd = chrono_types::make_shared<SynCopterDescriptionMessage>(a, all);
    cd->SetVisualizationFiles("copter.obj", "prop.obj");
    cd->SetNumProps(4);
    emit("copter_description", {cd});

    auto scm = chrono_types::make_shared<SynSCMMessage>(b, all);
    scm->time = 3.25;
    scm->modified_nodes = {{ChVector2i(-3, 4), -0.125}, {ChVector2i(5, -6), 0.25}, {ChVector2i(0, 0), 0.0}};
    emit("scm", {scm});
    emit("scm_empty", {chrono_types::make_shared<SynSCMMessage>(b, all)});

    auto spat = chrono_types::make_shared<SynSPATMessage>(a, all);
    spat->time = 4.5;
    spat->SetColor(0, 0, 0, LaneColor::GREEN);
    spat->SetColor(0, 1, 2, LaneColor::YELLOW);
    spat->SetColor(1, 0, 3, LaneColor::RED);
    spat->SetColor(0, 1, 2, LaneColor::RED);  // changes the existing lane
    emit("spat", {spat});
    emit("spat_empty", {chrono_types::make_shared<SynSPATMessage>(a, all)});

    auto map = chrono_types::make_shared<SynMAPMessage>(a, all);
    map->time = 1.25;
    map->AddLane(0, 0, ApproachLane(3.5, {ChVector3d(0, 0, 0), ChVector3d(10, 0.5, 0)}));
    map->AddLane(2, 1, ApproachLane(3.0, {ChVector3d(-1, 2, 0.25)}));  // pads blank intersections and approaches
    map->AddLane(2, 1, ApproachLane(2.75, {}));
    emit("map", {map});
    emit("map_empty", {chrono_types::make_shared<SynMAPMessage>(a, all)});

    auto env = chrono_types::make_shared<SynEnvironmentMessage>(a, all);
    env->map_message->SetSourceKey(b);
    env->map_message->time = 0.5;
    env->map_message->AddLane(1, 0, ApproachLane(3.5, {ChVector3d(1, 2, 3)}));
    env->spat_message->time = 0.5;
    env->spat_message->SetColor(1, 0, 0, LaneColor::YELLOW);
    emit("environment", {env});

    emit("simulation_quit", {chrono_types::make_shared<SynSimulationMessage>(AgentKey(), AgentKey(), true)});
    emit("simulation_continue", {chrono_types::make_shared<SynSimulationMessage>(a, b, false)});

    auto approach = chrono_types::make_shared<SynApproachMessage>(a, all);
    approach->time = 2;
    approach->lanes.push_back(ApproachLane(3.5, {ChVector3d(0, 1, 2)}));
    emit("approach_toplevel", {approach});

    auto w2 = wheeled(1.5, 2);
    emit("batch", {w2, scm, spat, chrono_types::make_shared<SynSimulationMessage>(AgentKey(), AgentKey(), true)});
    emit("batch_empty", {});
    // The first buffer of a fresh manager carries the constructor's dead bytes behind it.
    emit("deadbytes_first_buffer", {wheeled(0.25, 2)}, false);

    std::ofstream managerfile("synchrono-manager.hex", std::ios::binary);
    auto state = [&](const std::string& name, SynFlatBuffersManager& m) {
        auto bytes = m.ToMessageBuffer();
        managerfile << name << ' ' << m.GetSize() << ' ' << (bytes.empty() ? std::string("-") : hex(bytes)) << '\n';
    };
    auto first = wheeled(0.25, 2);
    {
        SynFlatBuffersManager m;
        state("constructed", m);
        m.Reset();
        state("reset", m);
        m.AddMessage(first);
        m.AddMessage(scm);
        state("added", m);
        m.Finish(true);
        state("two_prefixed", m);
        m.Reset();
        m.AddMessage(first);
        m.AddMessage(scm);
        m.Finish(false);
        state("two_unprefixed", m);
    }
    {
        SynFlatBuffersManager m;
        m.AddMessage(first);
        m.AddMessage(scm);
        m.Finish(true);
        state("no_reset", m);
    }
    {
        SynFlatBuffersManager m;
        m.Reset();
        m.AddMessage(first);
        m.Finish(true);
        state("one", m);
        m.AddMessage(scm);
        m.Finish(true);
        state("accumulate", m);
    }
    const char* wheeled_json = R"({"Name": "SUV", "Type": "Vehicle", "Template": "WheeledVehicle",
  "Zombie": {"Chassis Visualization File": "Nissan_Patrol/suv_chassis.obj",
    "Wheel Visualization File": "Nissan_Patrol/suv_rim.obj", "Tire Visualization File": "Nissan_Patrol/suv_tire.obj",
    "Number of Wheels": 4}})";
    const char* tracked_json = R"({"Name": "M113", "Type": "Vehicle", "Template": "TrackedVehicle",
  "Zombie": {"Chassis Visualization File": "M113/meshes/Chassis.obj",
    "Track Shoe Visualization File": "M113/meshes/TrackShoeSinglePin.obj",
    "Left Sprocket Visualization File": "M113/meshes/SprocketSinglePin_L.obj",
    "Right Sprocket Visualization File": "M113/meshes/SprocketSinglePin_R.obj",
    "Left Idler Visualization File": "M113/meshes/Idler_L.obj", "Right Idler Visualization File": "M113/meshes/Idler_R.obj",
    "Left Road Wheel Visualization File": "M113/meshes/Roller_L.obj",
    "Right Road Wheel Visualization File": "M113/meshes/Roller_R.obj",
    "Number of Track Shoes": 127, "Number of Sprockets": 2, "Number of Idlers": 2, "Number of Road Wheels": 10}})";
    std::ofstream("wheeled_zombie.json") << wheeled_json;
    std::ofstream("tracked_zombie.json") << tracked_json;
    {
        auto wheeled_description = chrono_types::make_shared<SynWheeledVehicleDescriptionMessage>(a, all);
        wheeled_description->SetZombieVisualizationFilesFromJSON("wheeled_zombie.json");
        auto tracked_description = chrono_types::make_shared<SynTrackedVehicleDescriptionMessage>(a, all);
        tracked_description->SetZombieVisualizationFilesFromJSON("tracked_zombie.json");
        SynFlatBuffersManager m;
        m.Reset();
        m.AddMessage(wheeled_description);
        m.Finish();
        state("wheeled_from_json", m);
        m.Reset();
        m.AddMessage(tracked_description);
        m.Finish();
        state("tracked_from_json", m);
    }
    return 0;
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++20 -DFLATBUFFERS_USE_STD_SPAN=1 -O0 -g0 -DNDEBUG \
    -DEIGEN_DONT_PARALLELIZE -DSYN_API_COMPILE -ffunction-sections -fdata-sections \
    -I"$root/src" -I"$build" -isystem "$inc" -isystem "$fb" reference.cpp \
    "$root/src/chrono_vehicle/ChVehicleDataPath.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference
./reference
