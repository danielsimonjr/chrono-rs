#!/usr/bin/env bash
# Usage: bash chrono-io-readers.sh BUILD OUT
# What the readers of ChUtilsJSON.h and ChUtilsYAML.h make of small documents. Each line of cases.txt:
#   json|yaml<TAB>FUNCTION<TAB>OPTIONS<TAB>DOCUMENT<TAB>RESULT
# OPTIONS and RESULT are JSON. DOCUMENT is the text of the file, with \n for a line break; a YAML function reads
# the node "v" of its document, or the whole document. RESULT is "error" when the C++ throws. Numbers have 17
# digits and are in the unit of the file, angles of a rotation become a quaternion [w,x,y,z]. A color of -1 is
# no color, a mesh is given by the images of the origin and of the unit points of its axes. The program runs in a folder that holds model/model.yaml, model/box.obj and data/box.obj.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/chrono-io-readers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionInterp.h"
#include "chrono/functions/ChFunctionPoly.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionRepeat.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono/input_output/ChUtilsYAML.h"
#include "chrono_thirdparty/rapidjson/stringbuffer.h"
#include "chrono_thirdparty/rapidjson/writer.h"

using namespace chrono;
using utils::ChBodyGeometry;

static std::ofstream out;

static std::string N(double v) {
    std::ostringstream s;
    s << std::setprecision(17) << v;
    return s.str();
}
static std::string S(const std::string& t) {
    return "\"" + t + "\"";
}
static std::string L(const std::vector<std::string>& items) {
    std::string s = "[";
    for (size_t i = 0; i < items.size(); i++)
        s += (i ? "," : "") + items[i];
    return s + "]";
}
static std::string O(const std::vector<std::pair<std::string, std::string>>& items) {
    std::string s = "{";
    for (size_t i = 0; i < items.size(); i++)
        s += (i ? "," : "") + S(items[i].first) + ":" + items[i].second;
    return s + "}";
}
static std::string V(const ChVector3d& v) {
    return L({N(v.x()), N(v.y()), N(v.z())});
}
static std::string V(const ChVector2d& v) {
    return L({N(v.x()), N(v.y())});
}
static std::string Q(const ChQuaterniond& q) {
    return L({N(q.e0()), N(q.e1()), N(q.e2()), N(q.e3())});
}
static std::string C(const ChColor& c) {
    return L({N(c.R), N(c.G), N(c.B)});
}
static std::string Color(const ChColor& c) {
    return c.R < 0 ? "null" : C(c);
}
static std::string Material(const ChContactMaterialData& m) {
    return O({{"mu", N(m.mu)}, {"cr", N(m.cr)}, {"young", N(m.Y)}, {"poisson", N(m.nu)},
              {"kn", N(m.kn)}, {"gn", N(m.gn)}, {"kt", N(m.kt)}, {"gt", N(m.gt)}});
}
template <class T>
static std::string List(const std::vector<T>& items, std::function<std::string(const T&)> f) {
    std::vector<std::string> s;
    for (const auto& i : items)
        s.push_back(f(i));
    return L(s);
}
static std::string Mesh(const ChBodyGeometry::TrimeshShape& m) {
    // The constructor moves the vertices: the images of the origin and of the unit points of X, Y and Z.
    const auto& v = m.trimesh->GetCoordsVertices();
    return O({{"corners", L({V(v[0]), V(v[1]), V(v[3]), V(v[4])})}, {"radius", N(m.radius)}, {"material", N(m.matID)}, {"color", Color(m.color)}});
}
static std::string Geometry(const ChBodyGeometry& g) {
    using G = ChBodyGeometry;
    auto sphere = [](const G::SphereShape& s) { return O({{"pos", V(s.pos)}, {"radius", N(s.radius)}, {"material", N(s.matID)}, {"color", Color(s.color)}}); };
    auto box = [](const G::BoxShape& s) { return O({{"pos", V(s.pos)}, {"rot", Q(s.rot)}, {"dims", V(s.dims)}, {"material", N(s.matID)}, {"color", Color(s.color)}}); };
    auto cyl = [](const G::CylinderShape& s) {
        return O({{"pos", V(s.pos)}, {"rot", Q(s.rot)}, {"radius", N(s.radius)}, {"length", N(s.length)}, {"material", N(s.matID)}, {"color", Color(s.color)}});
    };
    auto hull = [](const G::ConvexHullsShape& s) { return O({{"material", N(s.matID)}}); };
    return O({{"materials", List<ChContactMaterialData>(g.materials, Material)},
              {"coll_spheres", List<G::SphereShape>(g.coll_spheres, sphere)},
              {"coll_boxes", List<G::BoxShape>(g.coll_boxes, box)},
              {"coll_cylinders", List<G::CylinderShape>(g.coll_cylinders, cyl)},
              {"coll_hulls", List<G::ConvexHullsShape>(g.coll_hulls, hull)},
              {"coll_meshes", List<G::TrimeshShape>(g.coll_meshes, Mesh)},
              {"vis_model_file", g.vis_model_file.empty() ? "null" : S(g.vis_model_file)},
              {"vis_spheres", List<G::SphereShape>(g.vis_spheres, sphere)},
              {"vis_boxes", List<G::BoxShape>(g.vis_boxes, box)},
              {"vis_cylinders", List<G::CylinderShape>(g.vis_cylinders, cyl)},
              {"vis_meshes", List<G::TrimeshShape>(g.vis_meshes, Mesh)}});
}
static std::string Table(const std::map<double, double>& t) {
    std::vector<std::string> s;
    for (const auto& p : t)
        s.push_back(L({N(p.first), N(p.second)}));
    return L(s);
}
static std::string Function(std::shared_ptr<ChFunction> f) {
    if (auto g = std::dynamic_pointer_cast<ChFunctionRepeat>(f))
        return O({{"type", S("REPEAT")}, {"start", N(g->GetSliceStart())}, {"width", N(g->GetSliceWidth())}, {"shift", N(g->GetSliceShift())}, {"base", Function(g->GetRepeatedFunction())}});
    if (auto g = std::dynamic_pointer_cast<ChFunctionConst>(f))
        return O({{"type", S("CONSTANT")}, {"value", N(g->GetConstant())}});
    if (auto g = std::dynamic_pointer_cast<ChFunctionPoly>(f)) {
        std::vector<std::string> c;
        for (double x : g->GetCoefficients())
            c.push_back(N(x));
        return O({{"type", S("POLYNOMIAL")}, {"coefficients", L(c)}});
    }
    if (auto g = std::dynamic_pointer_cast<ChFunctionSine>(f))
        return O({{"type", S("SINE")}, {"amplitude", N(g->GetAmplitude())}, {"frequency", N(g->GetFrequency())}, {"phase", N(g->GetPhase())}, {"shift", N(g->GetShift())}});
    if (auto g = std::dynamic_pointer_cast<ChFunctionRamp>(f))
        return O({{"type", S("RAMP")}, {"intercept", N(g->GetStartVal())}, {"slope", N(g->GetAngularCoeff())}});
    if (auto g = std::dynamic_pointer_cast<ChFunctionInterp>(f))
        return O({{"type", S("DATA")}, {"data", Table(g->GetTable())}});
    return O({{"type", S("CONTROLLER")}});
}

static std::string escaped(const std::string& t) {
    std::string s;
    for (char c : t)
        s += c == '\n' ? std::string("\\n") : std::string(1, c);
    return s;
}
static void row(const char* format, const std::string& name, const std::string& options, const std::string& text, std::function<std::string()> f) {
    std::string result;
    try {
        result = f();
    } catch (const std::exception&) {
        result = S("error");
    }
    out << format << '\t' << name << '\t' << options << '\t' << escaped(text) << '\t' << result << '\n';
}
using JsonReader = std::function<std::string(const rapidjson::Value&)>;
static void json(const std::string& name, const std::string& text, JsonReader f, const std::string& options = "{}") {
    row("json", name, options, text, [&]() {
        rapidjson::Document d;
        d.Parse(text.c_str());
        if (d.HasParseError())
            throw std::runtime_error("the case is not JSON");
        return f(d);
    });
}
using YamlReader = std::function<std::string(const YAML::Node&)>;
static void yaml(const std::string& name, const std::string& text, YamlReader f, const std::string& options = "{}") {
    row("yaml", name, options, text, [&]() {
        YAML::Node d = YAML::Load(text);
        return f(d["v"] ? d["v"] : d);
    });
}

static void json_cases() {
    int n = 0;
    for (const std::string text : {"{\n// a comment\n\"a\": [1, 2.5, /* two */ true],\n\"b\": {\"c\": null, \"d\": \"x\"}\n}", "[]", "null", "{\"a\": }", "", "17"}) {
        std::string file = "file" + std::to_string(n++) + ".json";
        std::ofstream(file) << text;
        row("json", "ReadFileJSON", "{}", text, [&]() {
            rapidjson::Document d;
            ReadFileJSON(file, d);
            rapidjson::StringBuffer b;
            rapidjson::Writer<rapidjson::StringBuffer> w(b);
            d.Accept(w);
            return std::string(b.GetString());
        });
    }
    json("ReadVectorJSON", "[1, -2.5, 3e-3]", [](auto& v) { return V(ReadVectorJSON(v)); });
    json("ReadVector2JSON", "[0.1, 7]", [](auto& v) { return V(ReadVector2JSON(v)); });
    json("ReadQuaternionJSON", "[2, 0.1, -0.2, 0.3]", [](auto& v) { return Q(ReadQuaternionJSON(v)); });
    json("ReadCoordinateSystemJSON", R"({"Position": [1, 2, 3], "Rotation": [2, 0.1, -0.2, 0.3]})", [](auto& v) {
        auto c = ReadCoordinateSystemJSON(v);
        return O({{"pos", V(c.pos)}, {"rot", Q(c.rot)}});
    });
    json("ReadFrameJSON", R"({"Position": [1, 2, 3], "Orientation": [0.5, 0.5, -0.5, 0.5]})", [](auto& v) {
        auto c = ReadFrameJSON(v);
        return O({{"pos", V(c.GetPos())}, {"rot", Q(c.GetRot())}});
    });
    json("ReadColorJSON", "[0.1, 0.7, 1]", [](auto& v) { return C(ReadColorJSON(v)); });

    const std::string friction = R"("Coefficient of Friction": 0.7, "Coefficient of Restitution": 0.1)";
    const std::string properties = R"("Properties": {"Young Modulus": 2.1e7, "Poisson Ratio": 0.27})";
    const std::string coefficients = R"("Coefficients": {"Normal Stiffness": 1.5e5, "Normal Damping": 30.1, "Tangential Stiffness": 1.1e5, "Tangential Damping": 15.7})";
    for (const auto& text : {friction, friction + "," + properties, friction + "," + properties + "," + coefficients})
        json("ReadMaterialInfoJSON", "{" + text + "}", [](auto& v) { return Material(ReadMaterialInfoJSON(v)); });

    const std::string four = R"("Stiffness Linear": 7e6, "Damping Linear": 5e3, "Stiffness Rotational": 1.5e4, "Damping Rotational": 120)";
    const std::string dof = R"("DOF": {"Stiffness Linear": 1, "Damping Linear": 2, "Stiffness Rotational": 500, "Damping Rotational": 4})";
    for (const auto& text : {four, four + "," + dof})
        json("ReadBushingDataJSON", "{" + text + "}", [](auto& v) {
            auto b = ReadBushingDataJSON(v);
            return O({{"k_lin", N(b->K_lin)}, {"d_lin", N(b->D_lin)}, {"k_rot", N(b->K_rot)}, {"d_rot", N(b->D_rot)},
                      {"k_lin_dof", N(b->K_lin_dof)}, {"d_lin_dof", N(b->D_lin_dof)}, {"k_rot_dof", N(b->K_rot_dof)}, {"d_rot_dof", N(b->D_rot_dof)}});
        });
    for (const char* name : {"Lock", "Point Line", "Point Plane", "Revolute", "Spherical", "Prismatic", "Cylindrical", "Universal", "Screw", "lock"})
        json("ReadJointTypeJSON", S(name), [](auto& v) {
            const char* names[] = {"LOCK", "SPHERICAL", "REVOLUTE", "PRISMATIC", "CYLINDRICAL", "UNIVERSAL", "POINT_LINE", "POINT_PLANE"};
            return S(names[(int)ReadJointTypeJSON(v)]);
        });

    const std::string materials = "\"Materials\": [{" + friction + "}, {" + friction + "," + coefficients + "}]";
    const std::string shapes = R"("Shapes": [
{"Type": "SPHERE", "Material Index": 1, "Location": [1, 2, 3], "Radius": 0.5},
{"Type": "BOX", "Material Index": 0, "Location": [0, 0, 1], "Orientation": [0.5, 0.5, 0.5, -0.5], "Dimensions": [1, 2, 0.3]},
{"Type": "CYLINDER", "Material Index": 1, "Location": [0, 1, 0], "Axis": [1, 2, -2], "Radius": 0.3, "Length": 0.9},
{"Type": "CYLINDER", "Material Index": 0, "Location": [0, 1, 0], "Axis": [0, 1, 0], "Radius": 0.3, "Length": 0.9},
{"Type": "HULL", "Material Index": 1, "Filename": "box.obj"},
{"Type": "MESH", "Material Index": 0, "Filename": "box.obj", "Location": [0.1, 0, 0], "Contact Radius": 0.01},
{"Type": "TORUS", "Material Index": 0}])";
    const std::string visual = R"("Visualization": {"Mesh": "box.obj", "Primitives": [
{"Type": "SPHERE", "Location": [1, 2, 3], "Radius": 0.5},
{"Type": "BOX", "Location": [0, 0, 1], "Orientation": [0.5, 0.5, 0.5, -0.5], "Dimensions": [1, 2, 0.3]},
{"Type": "CYLINDER", "Location": [0, 1, 0], "Axis": [0, 0, -3], "Radius": 0.3, "Length": 0.9},
{"Type": "MESH", "Location": [0, 1, 0]}]})";
    for (const auto& text : {std::string("{}"), "{\"Contact\": {" + materials + "," + shapes + "}}", "{" + visual + "}",
                             "{\"Contact\": {" + materials + "," + shapes + "}, " + visual + "}", std::string("{\"Contact\": {\"Materials\": [], \"Shapes\": []}, \"Visualization\": {}}")})
        json("ReadBodyGeometryJSON", text, [](auto& v) { return Geometry(ReadBodyGeometryJSON(v)); });

    for (const char* text : {R"({})", R"({"Visualization": {"Type": "SEGMENT"}})", R"({"Visualization": {"Type": "SPRING"}})",
                             R"({"Visualization": {"Type": "SPRING", "Radius": 0.06, "Resolution": 150, "Turns": 15.5}})",
                             R"({"Visualization": {"Type": "SPRING", "Radius": "a", "Resolution": 2.5, "Turns": null}})",
                             R"({"Visualization": {"Type": "COIL"}})", R"({"Visualization": 3})"})
        json("ReadTSDAGeometryJSON", text, [](auto& v) {
            auto g = ReadTSDAGeometryJSON(v);
            if (g.vis_segment)
                return O({{"type", S("SEGMENT")}});
            if (g.vis_spring)
                return O({{"type", S("SPRING")}, {"radius", N(g.vis_spring->radius)}, {"resolution", N(g.vis_spring->resolution)}, {"turns", N(g.vis_spring->turns)}});
            return std::string("null");
        });

    const std::string spring = R"("Free Length": 0.5, "Preload": 40, "Spring Coefficient": 9000)";
    const std::string stops = R"("Minimum Length": 0.35, "Maximum Length": 0.65)";
    const std::string curve = R"("Spring Curve Data": [[-0.1, -900], [0, 0], [0.1, 1500]])";
    const std::string damping = R"("Damping Curve Data": [[-1, -700], [0, 0], [0.5, 300], [1, 1000]])";
    for (const auto& text : {spring, spring + "," + stops, R"("Free Length": 0.5, "Preload": 40, )" + curve, R"("Free Length": 0.5, )" + curve + "," + stops,
                             std::string(R"("Damping Coefficient": 1200)"), std::string(R"("Damping Coefficient": 1200, "Degressivity Compression": 3, "Degressivity Expansion": 1)"),
                             damping, spring + R"(, "Damping Coefficient": 1200)", spring + R"(, "Damping Coefficient": 1200, )" + stops,
                             R"("Free Length": 0.5, "Preload": -10, )" + curve + "," + damping + "," + stops,
                             std::string(R"("Preload": 5, "Deformation": [0.3, 0.5, 0.7], "Map Data": [[-1, -100, -50, -10], [0, 0, 1, 2], [1, 90, 60, 30]])"), std::string("")})
        json("ReadTSDAFunctorJSON", "{" + text + "}", [](auto& v) {
            double free_length = -1;
            auto f = ReadTSDAFunctorJSON(v, free_length);
            if (!f)
                return std::string("null");
            ChLinkTSDA link;
            std::vector<std::string> forces;
            for (double length : {0.3, 0.35, 0.4, 0.5, 0.57, 0.6, 0.68})
                for (double vel : {-1.0, -0.3, 0.0, 0.6})
                    forces.push_back(N(f->evaluate(0, free_length, length, vel, link)));
            return O({{"free_length", N(free_length)}, {"forces", L(forces)}});
        });
    const std::string angle = R"("Free Angle": 0.5, "Preload": 40)";
    for (const auto& text : {angle + R"(, "Spring Coefficient": 90)", angle + "," + curve, std::string(R"("Damping Coefficient": 12)"), damping,
                             angle + R"(, "Spring Coefficient": 90, "Damping Coefficient": 12)", angle + "," + curve + "," + damping, std::string("")})
        json("ReadRSDAFunctorJSON", "{" + text + "}", [](auto& v) {
            double free_angle = -1;
            auto f = ReadRSDAFunctorJSON(v, free_angle);
            if (!f)
                return std::string("null");
            ChLinkRSDA link;
            std::vector<std::string> torques;
            for (double a : {0.3, 0.45, 0.5, 0.57, 0.68})
                for (double vel : {-1.0, -0.3, 0.0, 0.6})
                    torques.push_back(N(f->evaluate(0, free_angle, a, vel, link)));
            return O({{"free_angle", N(free_angle)}, {"torques", L(torques)}});
        });

    // DOCUMENT is a list of tables, read one after the other by the same object.
    for (const char* text : {"[]", "[[[0, 1], [2, 5], [1, -3]]]", "[[[0, 1], [2, 5], [1, -3]], [[7, 8], [9, 10]]]"})
        json("ChMapData", text, [](auto& v) {
            ChMapData data;
            for (auto& table : v.GetArray())
                data.Read(table);
            ChFunctionInterp map;
            data.Set(map, 2, -0.5);
            std::vector<std::pair<double, double>> vec(1, {100, 200});
            data.Set(vec, 0.1, 3);
            data.Set(vec);
            std::vector<std::string> pairs;
            for (auto& p : vec)
                pairs.push_back(L({N(p.first), N(p.second)}));
            return O({{"map", Table(map.GetTable())}, {"pairs", L(pairs)}});
        }, R"({"x_factor": 2, "y_factor": -0.5})");
}

static std::string Handler(ChYamlFileHandler& h, const std::string& file) {
    std::stringstream info;
    auto* old = std::cout.rdbuf(info.rdbuf());
    h.PrintInfo();
    std::cout.rdbuf(old);
    std::string line;
    std::getline(info, line);
    std::string name;
    try {
        name = S(h.GetFilename(file));
    } catch (const std::exception&) {
        name = S("error");
    }
    return O({{"type", S(h.GetType() == ChYamlFileHandler::Type::ABS ? "ABS" : "REL")}, {"reference", S(h.GetReferenceDirectory())},
              {"relative", S(h.GetRelativePath())}, {"info", S(line)}, {"filename", name}});
}

static void yaml_cases() {
    // The handler: the constructor, Read, and the setters.
    yaml("ChYamlFileHandler", "a: 1", [](auto&) {
        ChYamlFileHandler h;
        return Handler(h, "box.obj");
    }, R"({"file": "box.obj"})");
    yaml("ChYamlFileHandler", "a: 1", [](auto&) {
        ChYamlFileHandler h;
        h.SetType(ChYamlFileHandler::Type::ABS);
        h.SetRelativePath("../data");
        return Handler(h, "model/box.obj");
    }, R"({"type": "ABS", "relative": "../data", "file": "model/box.obj"})");
    for (const std::string path : {"model/model.yaml", "model", "model.yaml", "missing"})
        for (const std::string relative : {".", "../data"})
            yaml("ChYamlFileHandler", "a: 1", [&](auto&) {
                ChYamlFileHandler h;
                h.SetReferenceDirectory(path);
                h.SetRelativePath(relative);
                return Handler(h, "box.obj");
            }, O({{"reference", S(path)}, {"relative", S(relative)}, {"file", S("box.obj")}}));
    for (const char* text : {"a: 1", "data_path:\n  type: RELATIVE", "data_path:\n  type: relative\n  root: ../data", "data_path:\n  type: ABSOLUTE\n  root: x",
                             "data_path:\n  type: anything", "data_path:\n  root: x"})
        yaml("ChYamlFileHandler::Read", text, [](auto& v) {
            ChYamlFileHandler h;
            h.SetReferenceDirectory("model/model.yaml");
            h.Read(v);
            return Handler(h, "box.obj");
        }, R"({"reference": "model/model.yaml", "file": "box.obj"})");

    const std::string major = CHRONO_VERSION_MAJOR, minor = CHRONO_VERSION_MINOR;
    for (const std::string text : {major + "." + minor, major + "." + minor + ".7", major + ".9", "3." + minor, major, major + "."})
        yaml("CheckVersion", "v: \"" + text + "\"", [](auto& v) {
            CheckVersion(v);
            return std::string("true");
        });

    for (const char* text : {"v: [1, -2.5, 3e-3]", "v: [1, 2]", "v: 3", "v: [1, a, 2]"})
        yaml("ReadVector", text, [](auto& v) { return V(ReadVector(v)); });
    for (const char* text : {"v: [0.1, 7]", "v: [1, 2, 3]"})
        yaml("ReadVector2", text, [](auto& v) { return V(ReadVector2(v)); });
    for (const char* text : {"v: [2, 0.1, -0.2, 0.3]", "v: [1, 2, 3]"})
        yaml("ReadQuaternion", text, [](auto& v) { return Q(ReadQuaternion(v)); });
    for (bool degrees : {true, false}) {
        const std::string options = degrees ? R"({"degrees": true})" : R"({"degrees": false})";
        for (const char* text : {"v: [30, -40, 100]", "v: [0.3, 0.2, -1.1]", "v: [1, 0, 0, 0]"})
            yaml("ReadCardanAngles", text, [=](auto& v) { return Q(ReadCardanAngles(v, degrees)); }, options);
        for (const char* text : {"v: [30, -40, 100]", "v: [2, 0.1, -0.2, 0.3]", "v: [1, 2]"})
            yaml("ReadRotation", text, [=](auto& v) { return Q(ReadRotation(v, degrees)); }, options);
        for (const char* text : {"v:\n  location: [1, 2, 3]\n  orientation: [30, -40, 100]", "v:\n  location: [1, 2, 3]\n  orientation: [2, 0.1, -0.2, 0.3]", "v:\n  location: [1, 2, 3]"})
            yaml("ReadCoordinateSystem", text, [=](auto& v) {
                auto c = ReadCoordinateSystem(v, degrees);
                return O({{"pos", V(c.pos)}, {"rot", Q(c.rot)}});
            }, options);
        const std::string repeat = "\n  repeat:\n    start: 0.5\n    width: 2\n    shift: 0.25";
        for (const std::string text : {"type: constant\n  value: 3.5", "type: POLYNOMIAL\n  coefficients: [1, 0, -2.5]", "type: SINE\n  amplitude: 2\n  frequency: 0.7",
                                       "type: SINE\n  amplitude: 2\n  frequency: 0.7\n  phase: 30\n  shift: 0.1", "type: RAMP\n  slope: 3", "type: RAMP\n  slope: 3\n  intercept: -1",
                                       "type: DATA\n  data:\n    - [1, 5]\n    - [0, 2]\n    - [3, -1]", "type: CONTROLLER", "type: SPLINE", "type: RAMP\n  intercept: 3", "value: 3"})
            for (const std::string& tail : {std::string(), repeat})
                yaml("ReadFunction", "v:\n  " + text + tail, [=](auto& v) { return Function(ReadFunction(v, degrees)); }, options);
    }
    const std::string material = "  coefficient_of_friction: 0.7\n  coefficient_of_restitution: 0.1\n";
    const std::string properties = "  physical_properties:\n    Young_modulus: 2.1e7\n    Poisson_ratio: 0.27\n";
    const std::string coefficients = "  coefficients:\n    normal_stiffness: 1.5e5\n    normal_damping: 30.1\n    tangential_stiffness: 1.1e5\n    tangential_damping: 15.7\n";
    for (const std::string text : {std::string("  name: a\n"), material, material + properties + coefficients, std::string("  physical_properties:\n    Young_modulus: 2e7\n")})
        yaml("ReadContactMaterialData", "v:\n" + text, [](auto& v) { return Material(ReadContactMaterialData(v)); });

    auto shapes = [](const std::string& extra) {
        return "      - type: SPHERE\n        location: [1, 2, 3]\n        radius: 0.5\n" + extra +
               "      - type: box\n        location: [0, 0, 1]\n        orientation: [90, 0, 30]\n        dimensions: [1, 2, 0.3]\n" + extra +
               "      - type: CYLINDER\n        location: [0, 1, 0]\n        axis: [1, 2, -2]\n        radius: 0.3\n        length: 0.9\n" + extra +
               "      - type: MESH\n        filename: box.obj\n" + extra +
               "      - type: MESH\n        filename: box.obj\n        location: [0.1, 0, 0]\n        orientation: [0, 0, 90]\n        scale: 2.5\n        contact_radius: 0.01\n" + extra;
    };
    const std::string steel = "        material: steel\n";
    const std::string materials = "    materials:\n      - name: rubber\n        coefficient_of_friction: 0.9\n      - name: steel\n        coefficient_of_friction: 0.3\n      - name: steel\n        coefficient_of_friction: 0.4\n";
    const std::string contact = "  contact:\n" + materials + "    shapes:\n" + shapes(steel) + "      - type: HULL\n        filename: box.obj\n        material: rubber\n      - type: TORUS\n        material: rubber\n";
    const std::string visual = "  visualization:\n    model_file: box.obj\n    shapes:\n" + shapes("        color: [0.1, 0.7, 1]\n") + "      - type: SPHERE\n        location: [0, 0, 0]\n        radius: 1\n";
    auto body = [&](const std::string& text, bool degrees, bool vis, bool coll, bool mats) {
        auto b = [](bool x) { return std::string(x ? "true" : "false"); };
        yaml("ReadBodyGeometry", text, [=](auto& v) {
            ChYamlFileHandler h;
            h.SetReferenceDirectory("model/model.yaml");
            return Geometry(*ReadBodyGeometry(v, h, degrees, vis, coll, mats));
        }, O({{"degrees", b(degrees)}, {"visualization", b(vis)}, {"collision", b(coll)}, {"materials", b(mats)}, {"reference", S("model/model.yaml")}}));
    };
    const std::string both = "v:\n" + contact + visual;
    body(both, true, true, true, true);
    body(both, false, true, true, true);
    body(both, true, false, true, true);
    body(both, true, true, false, true);
    body(both, true, false, false, true);
    body(both, true, true, true, false);
    body("v:\n  name: a\n", true, true, true, true);
    body("v:\n  contact:\n" + materials + "    shapes:\n      - type: SPHERE\n        material: wood\n        location: [0, 0, 0]\n        radius: 1\n", true, true, true, true);
    body("v:\n  visualization:\n    model_file: missing.obj\n", true, true, true, true);
    for (bool degrees : {true, false})
        yaml("ReadCollisionGeometry", "v:\n" + shapes("") + "      - type: HULL\n        filename: box.obj\n", [=](auto& v) {
            ChYamlFileHandler h;
            h.SetReferenceDirectory("model/model.yaml");
            return Geometry(*ReadCollisionGeometry(v, h, degrees));
        }, O({{"degrees", degrees ? "true" : "false"}, {"reference", S("model/model.yaml")}}));

    for (const char* text : {"v: [0.1, 0.7, 1]", "v: [0.1, 0.7]"})
        yaml("ReadColor", text, [](auto& v) { return C(ReadColor(v)); });
    const char* maps[] = {"BLACK_BODY", "BLUE", "BROWN", "COPPER", "FAST", "INFERNO", "JET", "KINDLMANN", "PLASMA", "RED_BLUE", "REGOLITH", "VIRIDIS"};
    for (const std::string name : {"BLACK_BODY", "BLUE", "BROWN", "COPPER", "FAST", "INFERNO", "JET", "KINDLMANN", "PLASMA", "RED_BLUE", "REGOLITH", "VIRIDIS", "plasma", "RAINBOW"})
        yaml("ReadColorMapType", "v: " + name, [&](auto& v) { return S(maps[(int)ReadColorMapType(v)]); });
    for (const std::string name : {"NONE", "PRIMITIVES", "MODEL_FILE", "collision", "MESH"})
        yaml("ReadVisualizationType", "v: " + name, [](auto& v) {
            switch (ReadVisualizationType(v)) {
                case VisualizationType::PRIMITIVES: return S("PRIMITIVES");
                case VisualizationType::MESH: return S("MESH");
                case VisualizationType::COLLISION: return S("COLLISION");
                default: return S("NONE");
            }
        });
    for (const std::string name : {"BARZILAI_BORWEIN", "PSOR", "APGD", "MINRES", "GMRES", "BICGSTAB", "PARDISO", "MUMPS", "SPARSE_LU", "sparse_qr", "JACOBI"})
        yaml("ReadSolverType", "v: " + name, [](auto& v) {
            switch (ReadSolverType(v)) {
                case ChSolver::Type::BARZILAIBORWEIN: return S("BARZILAI_BORWEIN");
                case ChSolver::Type::PSOR: return S("PSOR");
                case ChSolver::Type::APGD: return S("APGD");
                case ChSolver::Type::MINRES: return S("MINRES");
                case ChSolver::Type::GMRES: return S("GMRES");
                case ChSolver::Type::BICGSTAB: return S("BICGSTAB");
                case ChSolver::Type::PARDISO_MKL: return S("PARDISO");
                case ChSolver::Type::MUMPS: return S("MUMPS");
                case ChSolver::Type::SPARSE_LU: return S("SPARSE_LU");
                case ChSolver::Type::SPARSE_QR: return S("SPARSE_QR");
                default: return S("other");
            }
        });
    for (const std::string name : {"EULER_IMPLICIT_LINEARIZED", "EULER_IMPLICIT_PROJECTED", "EULER_IMPLICIT", "hht", "NEWMARK"})
        yaml("ReadIntegratorType", "v: " + name, [](auto& v) {
            switch (ReadIntegratorType(v)) {
                case ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED: return S("EULER_IMPLICIT_LINEARIZED");
                case ChTimestepper::Type::EULER_IMPLICIT_PROJECTED: return S("EULER_IMPLICIT_PROJECTED");
                case ChTimestepper::Type::EULER_IMPLICIT: return S("EULER_IMPLICIT");
                case ChTimestepper::Type::HHT: return S("HHT");
                default: return S("other");
            }
        });
    // The node "v" of these documents, and one that is not there.
    for (const char* text : {"v: ~", "v: 3", "v: [1, 2]", "v:\n  a: 1", "w: 1"})
        row("yaml", "PrintNodeType", "{}", text, [&]() {
            YAML::Node d = YAML::Load(text);
            std::stringstream s;
            auto* old = std::cout.rdbuf(s.rdbuf());
            PrintNodeType(d["v"]);
            std::cout.rdbuf(old);
            std::string line;
            std::getline(s, line);
            return S(line);
        });
}

int main(int, char** argv) {
    SetChronoDataPath("data/");
    out.open(argv[1]);
    json_cases();
    yaml_cases();
    return 0;
}
CPP
yaml=$(find "$build/lib" -name 'libyaml-cpp.so' -print -quit)
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -isystem "$eigen" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core ${yaml:+"$yaml"} -o "$tmp/reference"
mkdir "$tmp/run" "$tmp/run/model" "$tmp/run/data"
cd "$tmp/run"
touch model/model.yaml model.yaml
# A box from the origin to (1, 1, 1).
cat > model/box.obj <<'OBJ'
o box
v 0 0 0
v 1 0 0
v 1 1 0
v 0 1 0
v 0 0 1
v 1 0 1
v 1 1 1
v 0 1 1
f 1 3 2
f 1 4 3
f 5 6 7
f 5 7 8
f 1 2 6
f 1 6 5
f 2 3 7
f 2 7 6
f 3 4 8
f 3 8 7
f 4 1 5
f 4 5 8
OBJ
cp model/box.obj data/box.obj
"$tmp/reference" "$out/cases.txt" 2> "$tmp/log" > /dev/null
