#!/usr/bin/env bash
# Usage: bash vehicle-record.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The descriptive queries of ChPart, ChVehicle, ChWheeledVehicle and ChAxle, called on the real classes.
# OUT/vehicle-record.csv, headerless, rows of case, table, key, value with 17 significant digits. A string value is
# in double quotes, a flag is true or false, an empty list is [] and a missing value is null.
# Table `in` holds the record read through the getters of the parts and of their components before the calls below:
# absolute frames, masses, names, identifiers and the shapes that each visualization type creates. A key is the JSON
# path in the record. The other tables hold the results after the calls:
#   out   leaves of ExportComponentList (path, value)       bodies  GetBodyList (index, identifier)
#   log   LogSubsystemTypes (line number, text)             step    time, m_out_frame and m_next_out_time after Advance
#   file  <file>/frames: number of outputs; <file>/<index>: item names of the first output in file order
#   check lines of WriteCheckpoint                          query   single results by name
#   viol  LogConstraintViolations: <group>/<index>/<component>
# Case 0: a ChPart with one or more items of every component kind and the shape kinds, in the frame (1, 2, 3) turned
#   0.7 rad about (1, 2, 3); calls Create, SetVisualizationType(PRIMITIVES), RemoveVisualizationAsset of the second
#   shape of the first body. The position of the rotational spring is recomputed with the ChFrame call of
#   ChPart.cpp:421, because the exported one is undefined (a reference to a temporary, ChPart.cpp:408).
# Case 1: hmmwv/vehicle/HMMWV_Vehicle_4WD.json with TMeasy tires and the map powertrain, at (1, 2, 0.9) with yaw
#   0.3 rad and 3 m/s, after 6 steps of 1 ms without terrain contact; SetOutput(ASCII, FRAMES, dir, "run", 2.5 ms),
#   SetAxleOutput(1), SetSteeringOutput(0), SetDrivelineOutput; SetChassisVisualizationType(PRIMITIVES),
#   SetSteeringVisualizationType(MESH), SetSuspensionVisualizationType(PRIMITIVES).
# Case 2: mtv/vehicle/MTV_Vehicle_WalkingBeam.json (rear chassis, connector, subchassis, shaft brakes) at rest,
#   3 steps; SetOutput(ASCII, SERIES, dir, "beam", 1 ms), SetChassisOutput, SetSubchassisOutput(0), SetAxleOutput(0).
# Case 3: generic/vehicle/Vehicle_DoubleWishbones_ARB.json (anti-roll bars) at rest, not stepped, no calls.
# Case 4: ultra_tow/UT_Trailer.json renamed with SetName, behind a fixed HMMWV chassis at (1, 2, 0.9) with yaw 0.3 rad, on
#   TMeasy tires, not stepped. `out` holds ExportComponentList of the trailer chassis and suspension after
#   SetChassisVisualizationType(PRIMITIVES) and SetSuspensionVisualizationType(PRIMITIVES). Table `spindle` holds the
#   cylinders on the spindles (<set>/<side>/<index>) after SetWheelVisualizationType(PRIMITIVES), then also
#   SetTireVisualizationType(MESH) (the tire file names no mesh), then the tires alone.
# Cases 2 and 3 have no `out` table and only names, identifiers, tags and body states in table `in`.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-record.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <set>
#include <sstream>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCone.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledTrailer.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_thirdparty/rapidjson/writer.h"

using namespace chrono;
using namespace chrono::vehicle;
using std::string;
using std::to_string;

static int the_case = 0;
static bool full = true;

static void row(const string& table, const string& key, const string& value) {
    std::printf("%d,%s,%s,%s\n", the_case, table.c_str(), key.c_str(), value.c_str());
}
static string num(double v) {
    char b[40];
    std::snprintf(b, sizeof b, "%.17g", v);
    return b;
}
static string str(const string& s) {
    return "\"" + s + "\"";
}
static void in(const string& key, const string& value) {
    row("in", key, value);
}
static void in(const string& key, const ChVector3d& v) {
    for (int i = 0; i < 3; i++)
        in(key + "/" + to_string(i), num(v[i]));
}
static void in(const string& key, const ChFrame<>& f) {
    for (int i = 0; i < 3; i++)
        in(key + "/" + to_string(i), num(f.GetPos()[i]));
    for (int i = 0; i < 4; i++)
        in(key + "/" + to_string(i + 3), num(f.GetRot()[i]));
}
static void ref(const string& key, const ChObj& o) {
    in(key + "/name", str(o.GetName()));
    in(key + "/id", to_string(o.GetIdentifier()));
}

static void leaves(const string& path, const rapidjson::Value& v) {
    if (v.IsObject()) {
        if (v.ObjectEmpty())
            row("out", path, "{}");
        for (auto& m : v.GetObject())
            leaves(path + "/" + m.name.GetString(), m.value);
    } else if (v.IsArray()) {
        if (v.Empty())
            row("out", path, "[]");
        for (rapidjson::SizeType i = 0; i < v.Size(); i++)
            leaves(path + "/" + to_string(i), v[i]);
    } else if (v.IsString())
        row("out", path, str(v.GetString()));
    else if (v.IsBool())
        row("out", path, v.GetBool() ? "true" : "false");
    else
        row("out", path, num(v.GetDouble()));
}

static void shapes(const string& key, std::shared_ptr<ChVisualModel> model) {
    if (!model)
        return;
    int i = 0;
    for (const auto& s : model->GetShapeInstances()) {
        string k = key + "/" + to_string(i++);
        in(k + "/frame", s.frame);
        if (auto t = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape)) {
            in(k + "/kind", str("trimesh"));
            in(k + "/name", str(t->GetName()));
        } else if (auto f = std::dynamic_pointer_cast<ChVisualShapeModelFile>(s.shape)) {
            in(k + "/kind", str("modelFile"));
            in(k + "/name", str(f->GetFilename()));
        } else if (auto o = std::dynamic_pointer_cast<ChVisualShapeSphere>(s.shape)) {
            in(k + "/kind", str("sphere"));
            in(k + "/radius", num(o->GetRadius()));
        } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape)) {
            in(k + "/kind", str("cylinder"));
            in(k + "/radius", num(c->GetRadius()));
            in(k + "/height", num(c->GetHeight()));
        } else if (auto b = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape)) {
            in(k + "/kind", str("box"));
            in(k + "/lengths", b->GetLengths());
        } else
            in(k + "/kind", str("other"));
    }
}

template <class S>
static void functor(const string& k, S f) {
    rapidjson::Document d;
    auto v = f->exportJSON(d.GetAllocator());
    std::function<void(const string&, const rapidjson::Value&)> walk = [&](const string& p, const rapidjson::Value& x) {
        if (x.IsObject())
            for (auto& m : x.GetObject())
                walk(p + "/" + m.name.GetString(), m.value);
        else if (x.IsArray())
            for (rapidjson::SizeType i = 0; i < x.Size(); i++)
                walk(p + "/" + to_string(i), x[i]);
        else if (x.IsString())
            in(p, str(x.GetString()));
        else if (x.IsBool())
            in(p, x.GetBool() ? "true" : "false");
        else
            in(p, num(x.GetDouble()));
    };
    walk(k, v);
}

static void part(const string& p, ChPart& x, int tag, bool assets) {
    in(p + "/name", str(x.GetName()));
    in(p + "/template", str(x.GetTemplateName()));
    in(p + "/partTag", to_string(tag));
    in(p + "/output", x.OutputEnabled() ? "true" : "false");
    in(p + "/frame", x.GetTransform());
    const auto& c = x.GetComponents();
    string q = p + "/components/";
    if (assets)
        for (auto t : {VisualizationType::PRIMITIVES, VisualizationType::MESH}) {
            x.SetVisualizationType(t);
            for (size_t i = 0; i < c.bodies.size(); i++)
                shapes(q + "bodies/" + to_string(i) + "/assets/" + (t == VisualizationType::MESH ? "mesh" : "primitives"),
                       c.bodies[i]->GetVisualModel());
            x.SetVisualizationType(VisualizationType::NONE);
        }
    for (size_t i = 0; i < c.bodies.size(); i++) {
        auto& b = *c.bodies[i];
        string k = q + "bodies/" + to_string(i);
        ref(k, b);
        if (full) {
            in(k + "/mass", num(b.GetMass()));
            in(k + "/frame", (const ChFrame<>&)b);
            in(k + "/moments", b.GetInertiaXX());
            in(k + "/products", b.GetInertiaXY());
            if (b.GetVisualModel())
                in(k + "/shown", "[]");
        }
    }
    auto each = [&](const string& list, const auto& items, auto f) {
        int i = 0;
        for (const auto& s : items) {
            string k = q + list + "/" + to_string(i++);
            ref(k, *s);
            if (full)
                f(k, *s);
        }
    };
    auto bodies = [&](const string& k, const auto& l) {
        ref(k + "/body1", *static_cast<const ChBody*>(l.GetBody1()));
        ref(k + "/body2", *static_cast<const ChBody*>(l.GetBody2()));
    };
    each("markers", c.markers, [&](const string& k, ChMarker& m) {
        ref(k + "/body", *m.GetBody());
        in(k + "/frame", ChFrame<>(m.GetCoordsys()));
    });
    each("shafts", c.shafts, [&](const string& k, ChShaft& s) { in(k + "/inertia", num(s.GetInertia())); });
    each("joints", c.joints, [&](const string& k, ChLink& j) {
        bodies(k, j);
        in(k + "/frame", ChFrame<>(j.GetFrame2Abs()));
        in(k + "/relative", ChFrame<>(j.GetFrame2Rel()));
        auto v = j.GetConstraintViolation();
        for (int i = 0; i < v.size(); i++)
            in(k + "/violations/" + to_string(i), num(v[i]));
    });
    each("couples", c.couples, [&](const string& k, ChShaftsCouple& s) {
        ref(k + "/shaft1", *s.GetShaft1());
        ref(k + "/shaft2", *s.GetShaft2());
    });
    auto constraint = [&](const string& k, auto& s) {
        ref(k + "/shaft", *s.GetShaft());
        in(k + "/direction", s.GetShaftDirection());
    };
    each("rotations", c.shaft_body_rot, constraint);
    each("translations", c.shaft_body_trans, constraint);
    each("springs", c.tsdas, [&](const string& k, ChLinkTSDA& s) {
        bodies(k, s);
        in(k + "/point1", s.GetPoint1Abs());
        in(k + "/point2", s.GetPoint2Abs());
        in(k + "/rest", num(s.GetRestLength()));
        if (auto f = s.GetForceFunctor())
            functor(k + "/functor", f);
        else {
            in(k + "/stiffness", num(s.GetSpringCoefficient()));
            in(k + "/damping", num(s.GetDampingCoefficient()));
            in(k + "/preload", num(s.GetActuatorForce()));
        }
    });
    each("rotarySprings", c.rsdas, [&](const string& k, ChLinkRSDA& s) {
        bodies(k, s);
        in(k + "/frame", s.GetVisualModelFrame());
        in(k + "/rest", num(s.GetRestAngle()));
        if (auto f = s.GetTorqueFunctor())
            functor(k + "/functor", f);
        else {
            in(k + "/stiffness", num(s.GetSpringCoefficient()));
            in(k + "/damping", num(s.GetDampingCoefficient()));
            in(k + "/preload", num(s.GetActuatorTorque()));
        }
    });
    each("bushings", c.bushings, [&](const string& k, ChLoadBodyBody& l) {
        ref(k + "/body1", *l.GetBodyA());
        ref(k + "/body2", *l.GetBodyB());
        if (auto g = dynamic_cast<ChLoadBodyBodyBushingGeneric*>(&l))
            for (int i = 0; i < 36; i++) {
                in(k + "/stiffness/" + to_string(i), num(g->GetStiffnessMatrix()(i / 6, i % 6)));
                in(k + "/damping/" + to_string(i), num(g->GetDampingMatrix()(i / 6, i % 6)));
            }
    });
    each("linearMotors", c.lin_motors, bodies);
    each("rotaryMotors", c.rot_motors, bodies);
}

class TestPart : public ChPart {
  public:
    TestPart() : ChPart("before") {}
    string GetTemplateName() const override { return "TestPart"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
    void AddVisualizationAssets(VisualizationType vis) override {
        if (vis == VisualizationType::NONE)
            return;
        auto& b = m_components.bodies;
        ChFrame<> f(ChVector3d(0.1, -0.2, 0.3), QuatFromAngleX(0.4));
        if (vis == VisualizationType::PRIMITIVES) {
            b[0]->AddVisualShape(chrono_types::make_shared<ChVisualShapeSphere>(0.25), f);
            b[0]->AddVisualShape(chrono_types::make_shared<ChVisualShapeCone>(0.2, 0.5), f);
            b[0]->AddVisualShape(chrono_types::make_shared<ChVisualShapeCylinder>(0.15, 0.6), f);
            b[1]->AddVisualShape(chrono_types::make_shared<ChVisualShapeCone>(0.1, 0.3), f);
            b[1]->AddVisualShape(chrono_types::make_shared<ChVisualShapeBox>(1.0, 2.0, 3.0), f);
        } else {
            b[0]->AddVisualShape(chrono_types::make_shared<ChVisualShapeModelFile>("wheel.obj"), f);
            auto t = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
            t->SetMesh(chrono_types::make_shared<ChTriangleMeshConnected>());
            t->SetName("rim");
            b[1]->AddVisualShape(t, f);
        }
    }
    void RemoveVisualizationAssets() override {
        for (auto& b : m_components.bodies)
            ChPart::RemoveVisualizationAssets(b);
    }
    void Build(ChSystem& sys) {
        auto& c = m_components;
        m_xform = ChFrame<>(ChVector3d(1, 2, 3), QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()));
        for (int i = 0; i < 3; i++) {
            auto b = chrono_types::make_shared<ChBody>();
            b->SetName("body " + to_string(i));
            b->SetMass(2 + i);
            b->SetInertiaXX(ChVector3d(1 + i, 2, 3));
            b->SetInertiaXY(ChVector3d(0.1, 0.2 * i, -0.3));
            b->SetPos(ChVector3d(0.5 * i, 1 - i, 2));
            b->SetRot(QuatFromAngleY(0.3 * i + 0.1));
            sys.AddBody(b);
            c.bodies.push_back(b);
        }
        auto& b = c.bodies;
        auto marker = chrono_types::make_shared<ChMarker>();
        marker->SetName("point");
        marker->ImposeRelativeTransform(ChFrame<>(ChVector3d(0.1, 0.2, 0.3), QuatFromAngleZ(0.5)));
        b[1]->AddMarker(marker);
        c.markers.push_back(marker);
        for (int i = 0; i < 2; i++) {
            auto s = chrono_types::make_shared<ChShaft>();
            s->SetName("shaft " + to_string(i));
            s->SetInertia(0.4 + i);
            sys.AddShaft(s);
            c.shafts.push_back(s);
        }
        auto joint = chrono_types::make_shared<ChLinkLockRevolute>();
        joint->SetName("hinge");
        joint->Initialize(b[0], b[1], ChFrame<>(ChVector3d(0.2, 0.4, 0.6), QuatFromAngleX(0.8)));
        sys.AddLink(joint);
        c.joints.push_back(joint);
        auto gear = chrono_types::make_shared<ChShaftsGear>();
        gear->SetName("gear");
        gear->Initialize(c.shafts[0], c.shafts[1]);
        sys.Add(gear);
        c.couples.push_back(gear);
        auto rot = chrono_types::make_shared<ChShaftBodyRotation>();
        rot->SetName("to body");
        rot->Initialize(c.shafts[0], b[2], ChVector3d(0, 1, 0));
        sys.Add(rot);
        c.shaft_body_rot.push_back(rot);
        auto trans = chrono_types::make_shared<ChShaftBodyTranslation>();
        trans->SetName("along body");
        trans->Initialize(c.shafts[1], b[2], ChVector3d(1, 0, 0), ChVector3d(0, 0, 0));
        sys.Add(trans);
        c.shaft_body_trans.push_back(trans);
        auto spring = chrono_types::make_shared<ChLinkTSDA>();
        spring->SetName("spring");
        spring->Initialize(b[0], b[2], false, ChVector3d(0, 0.1, 0.2), ChVector3d(1, 1.1, 1.2));
        spring->SetSpringCoefficient(500);
        spring->SetDampingCoefficient(60);
        spring->SetActuatorForce(7);
        spring->SetRestLength(0.8);
        sys.AddLink(spring);
        c.tsdas.push_back(spring);
        auto shock = chrono_types::make_shared<ChLinkTSDA>();
        shock->SetName("shock");
        shock->Initialize(b[1], b[2], false, ChVector3d(0.3, 0.1, 0.2), ChVector3d(1, 1.5, 1.2));
        shock->RegisterForceFunctor(chrono_types::make_shared<utils::LinearDamperForce>(1234.5));
        sys.AddLink(shock);
        c.tsdas.push_back(shock);
        auto twist = chrono_types::make_shared<ChLinkRSDA>();
        twist->SetName("twist");
        twist->Initialize(b[0], b[1], ChFrame<>(ChVector3d(0.7, 0.4, 0.6), QuatFromAngleX(0.35)));
        twist->SetSpringCoefficient(50);
        twist->SetDampingCoefficient(6);
        twist->SetActuatorTorque(0.7);
        twist->SetRestAngle(0.08);
        sys.AddLink(twist);
        c.rsdas.push_back(twist);
        ChMatrixNM<double, 6, 6> K, R;
        for (int i = 0; i < 36; i++) {
            K(i / 6, i % 6) = 100 + i;
            R(i / 6, i % 6) = 10 + 0.5 * i;
        }
        auto generic = chrono_types::make_shared<ChLoadBodyBodyBushingGeneric>(b[0], b[1], ChFrame<>(), K, R);
        generic->SetName("bushing");
        auto sph = chrono_types::make_shared<ChLoadBodyBodyBushingSpherical>(b[1], b[2], ChFrame<>(), ChVector3d(1), ChVector3d(1));
        sph->SetName("ball");
        c.bushings.push_back(generic);
        c.bushings.push_back(sph);
        auto lin = chrono_types::make_shared<ChLinkMotorLinearPosition>();
        lin->SetName("slider");
        lin->Initialize(b[0], b[1], ChFrame<>());
        sys.AddLink(lin);
        c.lin_motors.push_back(lin);
        auto ang = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        ang->SetName("motor");
        ang->Initialize(b[1], b[2], ChFrame<>());
        sys.AddLink(ang);
        c.rot_motors.push_back(ang);
    }
};

static void part_case() {
    ChSystemNSC sys;
    TestPart p;
    p.Build(sys);
    part("", p, 7, true);
    rapidjson::Document d;
    d.Parse("{\"Type\":\"T\",\"Template\":\"U\",\"Name\":\"after\",\"Output\":true}");
    p.Create(d);
    p.SetVisualizationType(VisualizationType::PRIMITIVES);
    auto body = p.m_components.bodies[0];
    ChPart::RemoveVisualizationAsset(body, body->GetVisualModel()->GetShapeInstances()[1].shape);
    rapidjson::Document e;
    e.SetObject();
    p.ExportComponentList(e);
    // ChPart::ExportRotSpringList reads `pos` through a reference to a destroyed temporary frame (undefined
    // behaviour): write the point it documents instead, transformed by the same call.
    ChVector3d pos = p.m_components.rsdas[0]->GetVisualModelFrame().GetPos();
    pos = p.GetTransform().TransformPointParentToLocal(pos);
    for (int i = 0; i < 3; i++)
        e["rotational spring-dampers"][0]["pos"][i].SetDouble(pos[i]);
    leaves("", e);
}

static void record(WheeledVehicle& v) {
    in("/name", str(v.GetName()));
    in("/template", str(v.GetTemplateName()));
    in("/tag", to_string(v.GetVehicleTag()));
    part("/chassis", *v.GetChassis(), CHASSIS, full);
    auto name = [](const char* list, size_t i) { return string("/") + list + "/" + to_string(i); };
    for (size_t i = 0; i < v.m_chassis_rear.size(); i++)
        part(name("rearChassis", i), *v.m_chassis_rear[i], CHASSIS_REAR, false);
    for (size_t i = 0; i < v.m_chassis_connectors.size(); i++)
        part(name("connectors", i), *v.m_chassis_connectors[i], 0, false);
    for (size_t i = 0; i < v.m_subchassis.size(); i++)
        part(name("subchassis", i), *v.m_subchassis[i], SUBCHASSIS, false);
    for (size_t i = 0; i < v.m_steerings.size(); i++)
        part(name("steerings", i), *v.m_steerings[i], STEERING, full);
    for (size_t i = 0; i < v.m_axles.size(); i++) {
        string k = name("axles", i);
        auto& a = *v.m_axles[i];
        part(k + "/suspension", *a.m_suspension, SUSPENSION, full);
        part(k + "/brakes/0", *a.m_brake_left, 0, false);
        part(k + "/brakes/1", *a.m_brake_right, 0, false);
        for (size_t j = 0; j < a.m_wheels.size(); j++) {
            part(k + "/wheels/" + to_string(j) + "/part", *a.m_wheels[j], WHEEL, false);
            if (a.m_wheels[j]->GetTire())
                part(k + "/wheels/" + to_string(j) + "/tire", *a.m_wheels[j]->GetTire(), TIRE, false);
        }
        if (a.m_antirollbar)
            part(k + "/antiroll", *a.m_antirollbar, ANTIROLLBAR, false);
    }
    if (v.m_driveline)
        part("/driveline", *v.m_driveline, 0, false);
    if (v.m_powertrain_assembly) {
        part("/powertrain/engine", *v.GetEngine(), 0, false);
        part("/powertrain/transmission", *v.GetTransmission(), 0, false);
    }
}

static void results(WheeledVehicle& v) {
    int i = 0;
    for (auto& b : v.GetBodyList())
        row("bodies", to_string(i++), to_string(b->GetIdentifier()));
    row("query", "HasBushings", v.HasBushings() ? "true" : "false");
    string file = std::filesystem::temp_directory_path() / "vehicle-record-check.txt";
    v.WriteCheckpoint(ChCheckpoint::Format::ASCII, file);
    std::ifstream check(file);
    string line;
    for (i = 0; std::getline(check, line); i++)
        row("check", to_string(i), line);
    std::filesystem::remove(file);
}

// Item names in the first output of each database.
static void files(const string& dir) {
    std::set<std::filesystem::path> paths;
    for (auto& e : std::filesystem::directory_iterator(dir))
        paths.insert(e.path());
    for (auto& p : paths) {
        std::ifstream f(p);
        string line, name = p.filename();
        int frames = 0, items = 0;
        while (std::getline(f, line)) {
            if (line.find("Time") != string::npos)
                frames++;
            if (frames != 1 || line.empty() || line[0] == ' ')
                continue;
            auto a = line.find('\''), b = line.rfind('\'');
            if (a != string::npos && b > a)
                row("file", name + "/" + to_string(items++), str(line.substr(a + 1, b - a - 1)));
        }
        row("file", name + "/frames", to_string(frames));
    }
}

static void stepped(WheeledVehicle& v, int steps, double time) {
    row("step", "0/frame", to_string(v.m_out_frame));
    row("step", "0/next", num(v.m_next_out_time));
    for (int i = 1; i <= steps; i++) {
        row("step", to_string(i) + "/time", num(v.GetSystem()->GetChTime()));
        v.Synchronize(time + i * 1e-3, DriverInputs{0.3, 0.2, 0, 0});
        v.Advance(1e-3);
        row("step", to_string(i) + "/frame", to_string(v.m_out_frame));
        row("step", to_string(i) + "/next", num(v.m_next_out_time));
    }
}

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

// The systems are leaked: destroying a suspension assembly without its vehicle can crash inside the library.
static void trailer_case() {
    auto& sys = *new ChSystemNSC;
    auto& bench = *new Bench(&sys);
    auto& front = *new std::shared_ptr<ChChassis>(ReadChassisJSON(GetVehicleDataFile("hmmwv/chassis/HMMWV_Chassis.json")));
    front->Initialize(&bench, ChCoordsys<>(ChVector3d(1, 2, 0.9), QuatFromAngleZ(0.3)), 0);
    front->SetFixed(true);
    auto& t = *new WheeledTrailer(&sys, GetVehicleDataFile("ultra_tow/UT_Trailer.json"), false);
    row("query", "Name", str(t.GetName()));
    t.SetName("rear unit");
    t.Initialize(front);
    for (auto& axle : t.GetAxles())
        for (auto& wheel : axle->GetWheels())
            t.InitializeTire(ReadTireJSON(GetVehicleDataFile("ultra_tow/UT_TMeasyTire.json")), wheel, VisualizationType::NONE);
    sys.Update();
    in("/name", str(t.GetName()));
    in("/template", str(t.GetTemplateName()));
    part("/chassis", *front, CHASSIS, false);
    part("/rearChassis/0", *t.GetChassis(), CHASSIS_REAR, true);
    part("/connectors/0", *t.m_connector, 0, false);
    for (unsigned int i = 0; i < t.GetNumberAxles(); i++) {
        string k = "/axles/" + to_string(i);
        auto& a = *t.GetAxle(i);
        part(k + "/suspension", *a.m_suspension, SUSPENSION, true);
        for (size_t j = 0; j < a.m_wheels.size(); j++) {
            part(k + "/wheels/" + to_string(j) + "/part", *a.m_wheels[j], WHEEL, false);
            part(k + "/wheels/" + to_string(j) + "/tire", *a.m_wheels[j]->GetTire(), TIRE, false);
        }
    }
    t.SetChassisVisualizationType(VisualizationType::PRIMITIVES);
    t.SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
    row("query", "NumberAxles", to_string(t.GetNumberAxles()));
    auto& a = *t.GetAxle(0);
    std::pair<const char*, ChPart*> shown[] = {{"/chassis", t.GetChassis().get()}, {"/suspension", a.m_suspension.get()}};
    for (auto& [name, x] : shown) {
        rapidjson::Document e;
        e.SetObject();
        x->ExportComponentList(e);
        leaves(name, e);
    }
    // The shapes of a wheel and of its tire go to the spindle.
    t.SetSuspensionVisualizationType(VisualizationType::NONE);
    auto spindle = [&](const string& name) {
        for (int side = 0; side < 2; side++) {
            auto model = a.m_suspension->GetSpindle((VehicleSide)side)->GetVisualModel();
            int i = 0;
            for (const auto& s : model->GetShapeInstances()) {
                string k = name + "/" + to_string(side) + "/" + to_string(i++);
                auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                row("spindle", k + "/radius", num(c->GetRadius()));
                row("spindle", k + "/height", num(c->GetHeight()));
                for (int j = 0; j < 3; j++)
                    row("spindle", k + "/pos/" + to_string(j), num(s.frame.GetPos()[j]));
            }
            row("spindle", name + "/" + to_string(side) + "/count", to_string(i));
        }
    };
    t.SetWheelVisualizationType(VisualizationType::PRIMITIVES);
    spindle("wheel");
    t.SetTireVisualizationType(VisualizationType::MESH);
    spindle("both");
    t.SetWheelVisualizationType(VisualizationType::NONE);
    spindle("tire");
}

int main(int argc, char** argv) {
    SetChronoDataPath(string(argv[1]) + "/data/");
    SetVehicleDataPath(string(argv[1]) + "/data/vehicle/");
    std::setvbuf(stdout, nullptr, _IOLBF, 1 << 16);
    string dir = argv[2];
    part_case();
    the_case = 1;
    {
        WheeledVehicle v(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::NSC);
        v.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.9), QuatFromAngleZ(0.3)), 3);
        v.InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(
            ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineSimpleMap.json")),
            ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json"))));
        for (auto& axle : v.GetAxles())
            for (auto& wheel : axle->GetWheels())
                v.InitializeTire(ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json")), wheel, VisualizationType::NONE);
        std::filesystem::create_directories(dir + "/a");
        v.SetOutput(ChOutput::Format::ASCII, ChOutput::Mode::FRAMES, dir + "/a", "run", 2.5e-3);
        v.SetAxleOutput(1, true);
        v.SetSteeringOutput(0, true);
        v.SetDrivelineOutput(true);
        stepped(v, 6, 0);
        v.SetAxleOutput(1, false);
        v.SetSteeringOutput(0, false);
        v.SetDrivelineOutput(false);
        record(v);
        v.SetAxleOutput(1, true);
        v.SetSteeringOutput(0, true);
        v.SetDrivelineOutput(true);
        v.SetChassisVisualizationType(VisualizationType::PRIMITIVES);
        v.SetSteeringVisualizationType(VisualizationType::MESH);
        v.SetSuspensionVisualizationType(VisualizationType::PRIMITIVES);
        rapidjson::Document d;
        d.Parse(v.ExportComponentList().c_str());
        leaves("", d);
        results(v);
        std::ostringstream log;
        v.LogSubsystemTypes(log);
        std::istringstream lines(log.str());
        string line;
        for (int i = 0; std::getline(lines, line); i++)
            row("log", to_string(i), str(line));
        std::ostringstream viol;
        auto old = std::cout.rdbuf(viol.rdbuf());
        v.LogConstraintViolations();
        std::cout.rdbuf(old);
        std::istringstream text(viol.str());
        int group = -1, item = 0;
        while (std::getline(text, line)) {
            if (line.find("----") != string::npos) {
                group++;
                item = 0;
                row("viol", to_string(group), str(line));
            } else if (!line.empty())
                row("viol", to_string(group) + "/" + to_string(item++), str(line));
        }
    }
    files(dir + "/a");
    the_case = 2;
    full = false;
    {
        WheeledVehicle v(GetVehicleDataFile("mtv/vehicle/MTV_Vehicle_WalkingBeam.json"), ChContactMethod::NSC);
        v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT), 0);
        std::filesystem::create_directories(dir + "/b");
        v.SetOutput(ChOutput::Format::ASCII, ChOutput::Mode::SERIES, dir + "/b", "beam", 1e-3);
        record(v);
        v.SetChassisOutput(true);
        v.SetSubchassisOutput(0, true);
        v.SetAxleOutput(0, true);
        stepped(v, 3, 0);
        results(v);
    }
    files(dir + "/b");
    the_case = 3;
    {
        WheeledVehicle v(GetVehicleDataFile("generic/vehicle/Vehicle_DoubleWishbones_ARB.json"), ChContactMethod::NSC);
        v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT), 0);
        record(v);
        results(v);
    }
    the_case = 4;
    full = true;
    trailer_case();
    std::fflush(stdout);
    std::quick_exit(0);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/record"
"$tmp/record" "$repo" "$tmp" | grep -v '^Loaded\|^Open file' > "$out/vehicle-record.csv"
