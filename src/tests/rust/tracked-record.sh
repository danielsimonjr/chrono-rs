#!/usr/bin/env bash
# Usage: bash tracked-record.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The descriptive queries of ChTrackedVehicle, ChTrackAssembly and the parts of a track, called on the real classes.
# OUT/tracked-record.csv, headerless, rows of case, table, key, value with 17 significant digits; the values and the
# tables `in`, `out`, `log`, `step`, `file`, `check`, `bodies` and `query` are those of vehicle-record.sh. A track
# has the key /tracks/<0 left, 1 right>. More tables:
#   moved    the constraint violations of the joints of the idler (0 carrier revolute, 1 tensioner, 2 wheel revolute;
#            case 5) and of the first suspension (0 arm, 1 wheel; case 6) with the carrier, the idler wheel, the first
#            arm and its wheel moved by e (1, -0.3, 0.5) m and turned by -0.7 e about Z, then e about X, e = 0.01 to 0.04
#   viol     non-empty lines of LogConstraintViolations by line number
#   collide  <phase>/<path of the part>: ChBody::IsCollisionEnabled after phase A, EnableCollision(CHASSIS |
#            SPROCKET_LEFT | IDLER_RIGHT | WHEELS_RIGHT | SHOES_LEFT | ROLLERS_LEFT), and phase B, EnableCollision(ALL)
#            then SetSprocketCollide, SetIdlerCollide, SetRoadWheelCollide, SetRollerCollide and
#            SetTrackShoeCollide(false) one after the other: phase B0 is before them, B1 to B5 after each.
# The components of the first shoe are complete, those of the other shoes have names, identifiers and no numbers.
# Case 0: m113::M113 with single-pin shoes and chassis primitives at (1.5, -2, 0.75), yaw 0.4 rad and 2 m/s, after
#   Initialize; the calls SetTrackAssemblyOutput(LEFT) and SetSprocket, SetSuspension, SetRoadWheel and
#   SetTrackShoeVisualizationType(PRIMITIVES), SetIdler and SetIdlerWheelVisualizationType(MESH).
#   The query ChassisShoe0/1 tells whether the chassis can touch the shoes after SetChassisVehicleCollide(false/true).
# Case 1: the same vehicle after 3 steps of 0.5 ms without terrain; SetOutput(ASCII, FRAMES, dir, "run", 1 ms),
#   SetTrackAssemblyOutput(LEFT), SetOutput of the driveline and SetChassisOutput.
# Case 2: marder::Marder (support rollers) at rest, with SetRollerVisualizationType(PRIMITIVES), then 2 steps with
#   SetOutput(ASCII, SERIES, dir, "tank", 0.5 ms) and SetTrackAssemblyOutput(RIGHT).
# Cases 3 and 4: m113::M113 with double-pin and band-bushing shoes after Initialize, the left track with its first
#   shoe. The band shoe has no components without output (query BandComponents); the table holds those that
#   PopulateComponentList adds with output.
# Case 5: the left track of ChTrackTestRig with M113_TrackAssemblySinglePin_Distance_Left.json, a ChDistanceIdler.
# Case 6: that of rust/tests/track-rig-rotational.json, with ChRotationalDamperSuspension.
# The position of a rotational spring in the component list is recomputed: ChPart.cpp:408 reads it through a
# reference to a destroyed temporary.
# Case 1 and cases 3 to 6 have no assets.
# A shoe whose mesh file is missing has no assets: ChBodyGeometry crashes on it (Marder_TrackShoeSinglePin.cpp:132).
# The lists of the engine and transmission are cleared: ChEngineShafts fills them (ChEngine.cpp:27) before it creates
# its shafts, so they hold null pointers.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tracked-record.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <iostream>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono_models/vehicle/m113/M113.h"
#include "chrono_models/vehicle/marder/Marder.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/ChTrackedVehicle.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChDistanceIdler.h"
#include "chrono_vehicle/tracked_vehicle/suspension/ChRotationalDamperSuspension.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandBushing.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeSegmented.h"
#include "vehicle-record.h"

static bool assets = true;

static string pin(GuidePinType t) {
    return str(t == GuidePinType::CENTRAL_PIN ? "central" : "lateral");
}

static void wheel(const string& p, ChTrackWheel& w) {
    part(p + "/part", w, TRACK_WHEEL, assets);
    in(p + "/part/collide", w.GetBody()->IsCollisionEnabled() ? "true" : "false");
    in(p + "/guidePin", pin(w.GetType()));
}

// ChPart::GetTransform at the current state. The assembly does not update its wheels, and a rig updates no part.
static void update(ChPart& x) {
    x.InitializeInertiaProperties();
    x.UpdateInertiaProperties();
}

static void track(const string& p, ChTrackAssembly& t, bool shoes) {
    update(*t.GetSprocket());
    update(*t.GetIdlerWheel());
    update(*t.GetIdler());
    for (size_t i = 0; i < t.GetNumTrackSuspensions(); i++) {
        update(*t.GetRoadWheel(i));
        update(*t.GetTrackSuspension(i));
    }
    for (size_t i = 0; i < t.GetNumRollers(); i++)
        update(*t.GetRoller(i));
    for (size_t i = 0; i < t.GetNumTrackShoes(); i++)
        update(*t.GetTrackShoe(i));
    update(t);
    part(p + "/part", t, 0, false);
    part(p + "/sprocket", *t.GetSprocket(), SPROCKET, assets);
    in(p + "/sprocket/collide", t.GetSprocket()->GetGearBody()->IsCollisionEnabled() ? "true" : "false");
    part(p + "/brake", *t.GetBrake(), 0, false);
    part(p + "/idler/part", *t.GetIdler(), IDLER, assets);
    wheel(p + "/idler/wheel", *t.GetIdler()->GetIdlerWheel());
    for (size_t i = 0; i < t.GetNumTrackSuspensions(); i++) {
        string k = p + "/suspensions/" + to_string(i);
        auto s = t.GetTrackSuspension(i);
        part(k + "/part", *s, TRACK_SUSPENSION, assets);
        in(k + "/hasShock", s->m_has_shock ? "true" : "false");
        wheel(k + "/wheel", *s->GetRoadWheel());
    }
    for (size_t i = 0; i < t.GetNumRollers(); i++)
        wheel(p + "/rollers/" + to_string(i), *t.GetRoller(i));
    for (size_t i = 0; i < (shoes ? t.GetNumTrackShoes() : 1); i++) {
        string k = p + "/shoes/" + to_string(i);
        auto s = t.GetTrackShoe(i);
        bool all = full;
        full = full && i == 0;
        auto segmented = std::dynamic_pointer_cast<ChTrackShoeSegmented>(s);
        part(k + "/part", *s, SHOE, assets && i == 0 && (!segmented || std::filesystem::exists(segmented->m_geometry.vis_model_file)));
        full = all;
        in(k + "/part/collide", s->GetShoeBody()->IsCollisionEnabled() ? "true" : "false");
        in(k + "/guidePin", pin(s->GetType()));
        in(k + "/pitch", num(s->GetPitch()));
    }
}

static void record(ChTrackedVehicle& v) {
    in("/name", str(v.GetName()));
    in("/template", str(v.GetTemplateName()));
    in("/tag", to_string(v.GetVehicleTag()));
    part("/chassis", *v.GetChassis(), CHASSIS, assets);
    in("/chassis/collide", v.GetChassisBody()->IsCollisionEnabled() ? "true" : "false");
    track("/tracks/0", *v.m_tracks[0], true);
    track("/tracks/1", *v.m_tracks[1], true);
    part("/driveline", *v.m_driveline, 0, false);
    v.GetEngine()->m_components = {};
    v.GetTransmission()->m_components = {};
    part("/powertrain/engine", *v.GetEngine(), 0, false);
    part("/powertrain/transmission", *v.GetTransmission(), 0, false);
    in("/output/step", "0");
}

static void repair(ChPart& p, rapidjson::Value& list) {
    for (size_t i = 0; i < p.m_components.rsdas.size(); i++) {
        ChVector3d pos = p.m_components.rsdas[i]->GetVisualModelFrame().GetPos();
        pos = p.GetTransform().TransformPointParentToLocal(pos);
        for (int j = 0; j < 3; j++)
            list["rotational spring-dampers"][(rapidjson::SizeType)i]["pos"][j].SetDouble(pos[j]);
    }
}

static void export_list(ChTrackedVehicle& v) {
    rapidjson::Document d;
    d.Parse(v.ExportComponentList().c_str());
    const char* names[2] = {"left track", "right track"};
    for (int s = 0; s < 2; s++)
        for (size_t i = 0; i < v.m_tracks[s]->GetNumTrackSuspensions(); i++)
            repair(*v.m_tracks[s]->GetTrackSuspension(i), d[names[s]]["suspensions"][(rapidjson::SizeType)i]);
    leaves("", d);
}

static void lines(const string& table, const string& text) {
    std::istringstream all(text);
    string line;
    for (int i = 0; std::getline(all, line);)
        if (table != "viol" || !line.empty())
            row(table, to_string(i++), str(line));
}

static void logs(ChTrackedVehicle& v) {
    std::ostringstream log, viol;
    v.LogSubsystemTypes(log);
    lines("log", log.str());
    auto old = std::cout.rdbuf(viol.rdbuf());
    v.LogConstraintViolations();
    std::cout.rdbuf(old);
    lines("viol", viol.str());
}

static void queries(ChTrackedVehicle& v) {
    int i = 0;
    for (auto& b : v.GetBodyList())
        row("bodies", to_string(i++), to_string(b->GetIdentifier()));
    row("query", "HasBushings", v.HasBushings() ? "true" : "false");
    row("query", "ReportTrackLength0", num(v.m_tracks[0]->ReportTrackLength()));
    row("query", "ReportTrackLength1", num(v.m_tracks[1]->ReportTrackLength()));
}

static void checkpoint(ChTrackedVehicle& v) {
    string file = std::filesystem::temp_directory_path() / "tracked-record-check.txt";
    v.WriteCheckpoint(ChCheckpoint::Format::ASCII, file);
    std::ifstream check(file);
    string line;
    for (int i = 0; std::getline(check, line); i++)
        row("check", to_string(i), line);
    std::filesystem::remove(file);
}

static void collide(const string& phase, ChTrackedVehicle& v) {
    auto put = [&](const string& p, ChBody& b) { row("collide", phase + p, b.IsCollisionEnabled() ? "true" : "false"); };
    put("/chassis", *v.GetChassisBody());
    for (int s = 0; s < 2; s++) {
        auto& t = *v.m_tracks[s];
        string p = "/tracks/" + to_string(s);
        put(p + "/sprocket", *t.GetSprocket()->GetGearBody());
        put(p + "/idler/wheel/part", *t.GetIdlerWheel()->GetBody());
        for (size_t i = 0; i < t.GetNumTrackSuspensions(); i++)
            put(p + "/suspensions/" + to_string(i) + "/wheel/part", *t.GetRoadWheel(i)->GetBody());
        for (size_t i = 0; i < t.GetNumRollers(); i++)
            put(p + "/rollers/" + to_string(i) + "/part", *t.GetRoller(i)->GetBody());
        for (size_t i = 0; i < t.GetNumTrackShoes(); i += 20)
            put(p + "/shoes/" + to_string(i) + "/part", *t.GetTrackShoe(i)->GetShoeBody());
    }
}

static void collisions(ChTrackedVehicle& v) {
    namespace F = TrackedCollisionFlag;
    int flags = 0;
    for (F::Enum f : {F::CHASSIS, F::SPROCKET_LEFT, F::IDLER_RIGHT, F::WHEELS_RIGHT, F::SHOES_LEFT, F::ROLLERS_LEFT})
        flags |= static_cast<int>(f);
    v.EnableCollision(flags);
    collide("A", v);
    v.EnableCollision(static_cast<int>(F::ALL));
    collide("B0", v);
    v.SetSprocketCollide(false);
    collide("B1", v);
    v.SetIdlerCollide(false);
    collide("B2", v);
    v.SetRoadWheelCollide(false);
    collide("B3", v);
    v.SetRollerCollide(false);
    collide("B4", v);
    v.SetTrackShoeCollide(false);
    collide("B5", v);
    v.EnableCollision(static_cast<int>(F::ALL));
}

template <class V>
static void stepped(V& m, int steps, double step) {
    auto& v = m.GetVehicle();
    row("step", "0/frame", to_string(v.m_out_frame));
    row("step", "0/next", num(v.m_next_out_time));
    for (int i = 1; i <= steps; i++) {
        double time = v.GetSystem()->GetChTime();
        row("step", to_string(i) + "/time", num(time));
        m.Synchronize(time, DriverInputs{0.2, 0.5, 0, 0});
        m.Advance(step);
        row("step", to_string(i) + "/frame", to_string(v.m_out_frame));
        row("step", to_string(i) + "/next", num(v.m_next_out_time));
    }
}

static void rig(int number, const string& file) {
    the_case = number;
    ChTrackTestRig r(file, true, ChContactMethod::NSC);
    class Driver : public ChTrackTestRigDriver {
    };
    r.SetDriver(chrono_types::make_shared<Driver>());
    r.Initialize();
    track("/tracks/0", *r.GetTrackAssembly(), false);
    // Bodies out of place: the violations of the idler and of the first suspension, then their logs.
    auto& a = *r.GetTrackAssembly();
    auto idler = std::dynamic_pointer_cast<ChDistanceIdler>(a.GetIdler());
    auto arm = std::dynamic_pointer_cast<ChRotationalDamperSuspension>(a.GetTrackSuspension(0));
    int i = 0;
    for (auto body : {a.GetIdler()->GetCarrierBody(), a.GetIdler()->GetWheelBody(), a.GetTrackSuspension(0)->GetCarrierBody(),
                      a.GetTrackSuspension(0)->GetWheelBody()}) {
        double e = 1e-2 * ++i;
        body->SetPos(body->GetPos() + ChVector3d(e, -0.3 * e, 0.5 * e));
        body->SetRot(QuatFromAngleX(e) * QuatFromAngleZ(-0.7 * e) * body->GetRot());
    }
    r.GetSystem()->Update(0.0, UpdateFlags::UPDATE_ALL);
    auto violation = [](const string& joint, ChLinkBase& link) {
        auto c = link.GetConstraintViolation();
        for (int k = 0; k < c.size(); k++)
            row("moved", joint + "/" + to_string(k), num(c(k)));
    };
    std::ostringstream viol;
    auto old = std::cout.rdbuf(viol.rdbuf());
    if (idler) {
        violation("idler/0", *idler->m_revolute);
        violation("idler/1", *idler->m_tensioner);
        violation("idler/2", *idler->m_idler_wheel->m_revolute);
        idler->LogConstraintViolations();
    }
    if (arm) {
        violation("suspension/0", *arm->m_joint->GetAsLink());
        violation("suspension/1", *arm->m_road_wheel->m_revolute);
        arm->LogConstraintViolations();
    }
    std::cout.rdbuf(old);
    lines("viol", viol.str());
}

int main(int argc, char** argv) {
    SetChronoDataPath(string(argv[1]) + "/data/");
    SetVehicleDataPath(string(argv[1]) + "/data/vehicle/");
    std::setvbuf(stdout, nullptr, _IOLBF, 1 << 16);
    string dir = argv[2];
    using V = VisualizationType;
    {
        m113::M113 m;
        m.SetChassisCollisionType(CollisionType::PRIMITIVES);
        m.SetInitPosition(ChCoordsys<>(ChVector3d(1.5, -2, 0.75), QuatFromAngleZ(0.4)));
        m.SetInitFwdVel(2);
        m.Initialize();
        auto& v = m.GetVehicle();
        record(v);
        v.SetTrackAssemblyOutput(LEFT, true);
        v.SetSprocketVisualizationType(V::PRIMITIVES);
        v.SetSuspensionVisualizationType(V::PRIMITIVES);
        v.SetRoadWheelVisualizationType(V::PRIMITIVES);
        v.SetTrackShoeVisualizationType(V::PRIMITIVES);
        v.SetIdlerVisualizationType(V::MESH);
        v.SetIdlerWheelVisualizationType(V::MESH);
        export_list(v);
        logs(v);
        queries(v);
        collisions(v);
        for (bool state : {false, true}) {
            v.SetChassisVehicleCollide(state);
            auto mask = v.GetChassisBody()->GetCollisionModel()->GetFamilyMask();
            row("query", string("ChassisShoe") + (state ? "1" : "0"), (mask >> VehicleCollisionFamily::SHOE_FAMILY) & 1 ? "true" : "false");
        }
        v.SetChassisVehicleCollide(false);
        v.SetTrackAssemblyOutput(LEFT, false);
        the_case = 1;
        std::filesystem::create_directories(dir + "/a");
        v.SetOutput(ChOutput::Format::ASCII, ChOutput::Mode::FRAMES, dir + "/a", "run", 1e-3);
        v.SetTrackAssemblyOutput(LEFT, true);
        v.m_driveline->SetOutput(true);
        v.SetChassisOutput(true);
        stepped(m, 3, 5e-4);
        v.SetTrackAssemblyOutput(LEFT, false);
        v.m_driveline->SetOutput(false);
        v.SetChassisOutput(false);
        assets = false;
        record(v);
        assets = true;
        logs(v);
        checkpoint(v);
    }
    files(dir + "/a");
    the_case = 2;
    {
        marder::Marder m;
        m.SetBrakeType(BrakeType::SHAFTS);
        m.Initialize();
        auto& v = m.GetVehicle();
        record(v);
        v.SetRollerVisualizationType(V::PRIMITIVES);
        export_list(v);
        logs(v);
        queries(v);
        collisions(v);
        std::filesystem::create_directories(dir + "/b");
        v.SetOutput(ChOutput::Format::ASCII, ChOutput::Mode::SERIES, dir + "/b", "tank", 5e-4);
        v.SetTrackAssemblyOutput(RIGHT, true);
        stepped(m, 2, 5e-4);
    }
    files(dir + "/b");
    assets = false;
    for (auto type : {TrackShoeType::DOUBLE_PIN, TrackShoeType::BAND_BUSHING}) {
        the_case = type == TrackShoeType::DOUBLE_PIN ? 3 : 4;
        m113::M113 m;
        m.SetTrackShoeType(type);
        m.SetInitPosition(ChCoordsys<>(ChVector3d(1.5, -2, 0.75), QuatFromAngleZ(0.4)));
        m.Initialize();
        auto& v = m.GetVehicle();
        if (type == TrackShoeType::BAND_BUSHING) {
            auto& c = v.m_tracks[0]->GetTrackShoe(0)->m_components;
            row("query", "BandComponents", to_string(c.bodies.size() + c.bushings.size()));
            auto s = v.m_tracks[0]->GetTrackShoe(0);
            s->m_output = true;
            s->PopulateComponentList();
            s->m_output = false;
        }
        track("/tracks/0", *v.m_tracks[0], false);
        row("query", "HasBushings", v.HasBushings() ? "true" : "false");
        row("query", "ReportTrackLength0", num(v.m_tracks[0]->ReportTrackLength()));
    }
    rig(5, GetVehicleDataFile("M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json"));
    rig(6, string(argv[1]) + "/rust/tests/track-rig-rotational.json");
}
CPP
flags=(-std=c++17 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
models=$repo/src/chrono_models/vehicle
# The sources of the two vehicles are compiled here, four at a time.
i=0
for source in "$tmp/main.cpp" "$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp; do
    printf '%s\0%s\0' "$source" "$tmp/$((i++)).o"
done | xargs -0 -n 2 -P 4 bash -c 'n=$#; exec "${@:1:n-2}" -c "${@:n-1:1}" -o "${@:n}"' compile "${CXX:-$compiler}" "${flags[@]}"
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/record"
"$tmp/record" "$repo" "$tmp" | grep '^[0-9],' > "$out/tracked-record.csv"
