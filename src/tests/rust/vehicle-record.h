// Rows of the part and vehicle records, shared by vehicle-record.sh and tracked-record.sh: the leaves of a JSON
// document, the shapes of a visual model, the getters of a ChPart with its components, and the item names of the
// output files. `the_case` numbers the rows and `full` adds the
// numbers of the components to their names and identifiers.
#pragma once
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <set>
#include <string>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono_vehicle/ChPart.h"
#include "chrono_thirdparty/rapidjson/document.h"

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
    else if (v.IsNull())
        row("out", path, "null");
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
        else if (x.IsNull())
            in(p, "{}");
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
