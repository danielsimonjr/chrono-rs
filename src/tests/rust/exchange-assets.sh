#!/usr/bin/env bash
# Usage: bash exchange-assets.sh BUILD OUT
# utils::WriteVisualizationAssets and the static functions of ChOutput on real Chrono objects:
#   assets.json          the bodies, visual shapes and links of the system, 17 digits, in the
#                        layout of writeVisualizationAssets of rust/web/chrono.mjs
#   assets-all.txt       the file of WriteVisualizationAssets(system, file)
#   assets-selected.txt  the bodies whose tag is not 9, no body lines, delimiter " ; "
#   output.txt           ChOutput: rows
#     format|mode VALUE NAME of GetFormatAsString and GetModeAsString
#     settings FORMAT MODE FPS of the default Settings
#     info FORMAT MODE FPS|text of PrintInfo, with \n for a line break
#     node CLASS, the input values, then | and SUPPORTED HAS_ROT HAS_SLOPE of GetMeshNodeState
#       with, for a supported node, position, velocity, rotation and angular velocity, slope
#     The input values: block values and rates of the class, or position, rotation, velocity and
#     angular velocity in the node frame of xyzrot.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/exchange-assets.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include "chrono/assets/ChVisualShapes.h"
#include "chrono/fea/ChNodeFEAcurv.h"
#include "chrono/fea/ChNodeFEAxyzDDD.h"
#include "chrono/fea/ChNodeFEAxyzP.h"
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/geometry/ChLineSegment.h"
#include "chrono/input_output/ChOutput.h"
#include "chrono/input_output/ChUtilsInputOutput.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::fea;
using std::make_shared;

static std::string V(const ChVector3d& v) {
    std::ostringstream s;
    s << std::setprecision(17) << '[' << v.x() << ',' << v.y() << ',' << v.z() << ']';
    return s.str();
}
static std::string Q(const ChQuaterniond& q) {
    std::ostringstream s;
    s << std::setprecision(17) << '[' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ']';
    return s.str();
}
static std::string Pose(const ChFrame<>& f) {
    return "\"position\":" + V(f.GetPos()) + ",\"rotation\":" + Q(f.GetRot());
}

// The record of a shape next to the shape itself, so that the text comes from one place.
struct Scene {
    std::shared_ptr<ChBody> body;
    std::string shapes;
    void Add(std::shared_ptr<ChVisualShape> shape, const ChFrame<>& frame, const std::string& record) {
        if (shape->GetNumMaterials() == 0 && !record.empty())
            colors(shape, record, frame, false);
        else if (!record.empty())
            colors(shape, record, frame, true);
        body->AddVisualShape(shape, frame);
    }
    void colors(std::shared_ptr<ChVisualShape> shape, const std::string& record, const ChFrame<>& frame, bool own) {
        std::ostringstream s;
        s << std::setprecision(17) << (shapes.empty() ? "" : ",\n") << "    {" << Pose(frame) << ',' << record;
        if (own) {
            auto c = shape->GetMaterial(0)->GetDiffuseColor();
            s << ",\"color\":[" << c.R << ',' << c.G << ',' << c.B << ']';
        }
        s << '}';
        shapes += s.str();
    }
};

static void Info(std::ostream& out, ChOutput::Format f, ChOutput::Mode m, double fps) {
    ChOutput::Settings s;
    s.format = f;
    s.mode = m;
    s.fps = fps;
    std::ostringstream text;
    auto old = std::cout.rdbuf(text.rdbuf());
    s.PrintInfo();
    std::cout.rdbuf(old);
    out << "info " << int(f) << ' ' << int(m) << ' ' << fps << '|';
    for (char c : text.str())
        c == '\n' ? out << "\\n" : out << c;
    out << '\n';
}

static void Node(std::ostream& out, const std::string& name, const std::vector<ChVector3d>& in, std::shared_ptr<ChNodeFEAbase> node) {
    out << "node " << name;
    for (const auto& v : in)
        out << ' ' << v.x() << ' ' << v.y() << ' ' << v.z();
    if (auto r = std::dynamic_pointer_cast<ChNodeFEAxyzrot>(node)) {
        auto q = r->GetRot();
        auto w = r->GetAngVelLocal();
        auto p = r->GetPos(), v = r->GetPosDt();
        out << ' ' << p.x() << ' ' << p.y() << ' ' << p.z() << ' ' << q.e0() << ' ' << q.e1() << ' ' << q.e2() << ' ' << q.e3()
            << ' ' << v.x() << ' ' << v.y() << ' ' << v.z() << ' ' << w.x() << ' ' << w.y() << ' ' << w.z();
    }
    auto s = ChOutput::GetMeshNodeState(node);
    out << " | " << s.supported << ' ' << s.has_rot << ' ' << s.has_slope;
    if (s.supported) {
        for (auto v : {s.pos, s.lin_vel})
            out << ' ' << v.x() << ' ' << v.y() << ' ' << v.z();
        if (s.has_rot)
            out << ' ' << s.rot.e0() << ' ' << s.rot.e1() << ' ' << s.rot.e2() << ' ' << s.rot.e3() << ' ' << s.ang_vel.x() << ' '
                << s.ang_vel.y() << ' ' << s.ang_vel.z();
        if (s.has_slope)
            out << ' ' << s.slope.x() << ' ' << s.slope.y() << ' ' << s.slope.z();
    }
    out << '\n';
}

int main(int, char** argv) {
    const std::string dir = argv[1];
    ChSystemNSC sys;

    // An active body whose reference frame is not at the center of mass, a fixed body, a sleeping
    // body without a visual model and a body that the selector leaves out.
    auto aux = make_shared<ChBodyAuxRef>();
    aux->SetFrameCOMToRef(ChFrame<>(ChVector3d(0.5, 0.25, 0), QuatFromAngleZ(0.3)));
    aux->SetFrameRefToAbs(ChFrame<>(ChVector3d(1.25, -2, 0.75), QuatFromAngleX(0.4) * QuatFromAngleY(-0.9)));
    auto fixed = make_shared<ChBody>();
    fixed->SetFixed(true);
    fixed->SetPos(ChVector3d(-3, 1e-7, 123456.789));
    auto asleep = make_shared<ChBody>();
    asleep->SetPos(ChVector3d(0, 0, 5));
    auto left_out = make_shared<ChBody>();
    left_out->SetPos(ChVector3d(7, 8, 9));
    left_out->SetTag(9);
    std::vector<Scene> scenes = {{aux, ""}, {fixed, ""}, {asleep, ""}, {left_out, ""}};
    for (auto& s : scenes)
        sys.AddBody(s.body);
    asleep->SetSleepingAllowed(true);
    asleep->SetSleeping(true);

    auto& a = scenes[0];
    const ChFrame<> tilt(ChVector3d(0.1, 0.2, -0.3), QuatFromAngleY(0.7));
    auto sphere = make_shared<ChVisualShapeSphere>(0.35);
    sphere->SetColor(ChColor(0.2f, 0.4f, 0.6f));
    a.Add(sphere, tilt, "\"type\":\"sphere\",\"values\":[0.35]");
    a.Add(make_shared<ChVisualShapeEllipsoid>(ChVector3d(1, 2, 3)), ChFrame<>(), "\"type\":\"ellipsoid\",\"values\":[0.5,1,1.5]");
    a.Add(make_shared<ChVisualShapeBox>(1, 0.5, 0.2), tilt, "\"type\":\"box\",\"values\":[0.5,0.25,0.1]");
    a.Add(make_shared<ChVisualShapeCapsule>(0.3, 1.1), tilt, "\"type\":\"capsule\",\"values\":[0.3,1.1]");
    a.Add(make_shared<ChVisualShapeCylinder>(0.4, 1.2), tilt, "\"type\":\"cylinder\",\"values\":[0.4,1.2]");
    a.Add(make_shared<ChVisualShapeCone>(0.6, 1.3), tilt, "\"type\":\"cone\",\"values\":[0.6,1.3]");
    a.Add(make_shared<ChVisualShapeRoundedBox>(2, 1, 0.5, 0.05), tilt, "\"type\":\"roundedBox\",\"values\":[1,0.5,0.25,0.05]");
    a.Add(make_shared<ChVisualShapeRoundedCylinder>(0.7, 1.4, 0.07), tilt, "\"type\":\"roundedCylinder\",\"values\":[0.7,1.4,0.07]");
    auto mesh = make_shared<ChVisualShapeTriangleMesh>();
    mesh->SetName("wheel mesh");
    a.Add(mesh, tilt, "\"type\":\"mesh\",\"name\":\"wheel mesh\"");
    auto curve = make_shared<ChVisualShapeLine>();
    curve->SetName("path");
    curve->SetLineGeometry(make_shared<ChLineBezier>(make_shared<ChBezierCurve>(std::vector<ChVector3d>{{0, 0, 0}, {1, 0, 0}, {1, 1, 0}})));
    a.Add(curve, tilt, "\"type\":\"bezier\",\"name\":\"path\"");
    // Kinds without a row: a line that is no Bezier curve, and a path.
    auto line = make_shared<ChVisualShapeLine>();
    line->SetLineGeometry(make_shared<ChLineSegment>(VNULL, VECT_X));
    a.Add(line, tilt, "");
    a.Add(make_shared<ChVisualShapePath>(), tilt, "");
    auto grey = make_shared<ChVisualShapeSphere>(1e-6);
    grey->SetColor(ChColor(0.5f, 0.5f, 0.5f));
    scenes[1].Add(grey, ChFrame<>(), "\"type\":\"sphere\",\"values\":[1e-6]");
    scenes[3].Add(make_shared<ChVisualShapeBox>(2, 2, 2), ChFrame<>(), "\"type\":\"box\",\"values\":[1,1,1]");

    // One link of each kind that has a row, and a weld that has none.
    std::vector<std::string> links;
    const ChFrame<> at(ChVector3d(0.5, 0.6, 0.7), QuatFromAngleX(1.1) * QuatFromAngleY(0.5) * QuatFromAngleZ(0.3));
    auto lock = [&](std::shared_ptr<ChLinkLock> link, const std::string& type) {
        link->Initialize(aux, fixed, at);
        sys.AddLink(link);
        if (!type.empty())
            links.push_back("{\"type\":\"" + type + "\"," + Pose(*link->GetMarker1() >> *link->GetBody1()) + "}");
    };
    lock(make_shared<ChLinkLockRevolute>(), "revolute");
    lock(make_shared<ChLinkLockSpherical>(), "spherical");
    lock(make_shared<ChLinkLockLock>(), "");
    lock(make_shared<ChLinkLockPrismatic>(), "prismatic");
    lock(make_shared<ChLinkLockCylindrical>(), "cylindrical");
    auto universal = make_shared<ChLinkUniversal>();
    universal->Initialize(aux, fixed, at);
    sys.AddLink(universal);
    links.push_back("{\"type\":\"universal\"," + Pose(universal->GetFrame1Abs()) + ",\"rotation2\":" + Q(universal->GetFrame2Abs().GetRot()) + "}");
    auto points = [&](const std::string& type, const ChVector3d& p, const ChVector3d& q, const std::string& rest) {
        links.push_back("{\"type\":\"" + type + "\",\"point1\":" + V(p) + ",\"point2\":" + V(q) + rest + "}");
    };
    auto tsda = make_shared<ChLinkTSDA>();
    tsda->Initialize(aux, fixed, false, ChVector3d(1, 2, 3), ChVector3d(0.1, 0.2, 0.3));
    tsda->AddVisualShape(make_shared<ChVisualShapeSegment>());
    tsda->AddVisualShape(make_shared<ChVisualShapeSphere>(1));
    tsda->AddVisualShape(make_shared<ChVisualShapeSpring>(0.05, 80, 15));
    sys.AddLink(tsda);
    points("tsda", tsda->GetPoint1Abs(), tsda->GetPoint2Abs(), ",\"visuals\":[\"segment\",\"coil\"]");
    auto plain = make_shared<ChLinkTSDA>();
    plain->Initialize(aux, fixed, false, ChVector3d(-1, 0, 0), ChVector3d(0, -1, 0));
    sys.AddLink(plain);
    points("tsda", plain->GetPoint1Abs(), plain->GetPoint2Abs(), "");
    auto distance = make_shared<ChLinkDistance>();
    distance->Initialize(aux, fixed, false, ChVector3d(4, 5, 6), ChVector3d(6, 5, 4));
    sys.AddLink(distance);
    points("distance", distance->GetEndPoint1Abs(), distance->GetEndPoint2Abs(), "");
    auto crank = make_shared<ChLinkRevoluteSpherical>();
    crank->Initialize(aux, fixed, false, ChVector3d(0, 1, 2), VECT_Z, ChVector3d(2, 1, 2));
    sys.AddLink(crank);
    points("revoluteSpherical", crank->GetPoint1Abs(), crank->GetPoint2Abs(), "");

    std::ofstream json(dir + "/assets.json");
    json << "{\"bodies\":[";
    for (size_t i = 0; i < scenes.size(); i++) {
        const auto& s = scenes[i];
        json << (i ? ",\n" : "\n") << "  {\"id\":" << s.body->GetIdentifier() << ",\"active\":" << (s.body->IsActive() ? "true" : "false") << ','
             << Pose(s.body->GetFrameRefToAbs()) << ",\"shapes\":[" << (s.shapes.empty() ? "" : "\n") << s.shapes << "]}";
    }
    json << "],\n\"links\":[";
    for (size_t i = 0; i < links.size(); i++)
        json << (i ? ",\n  " : "\n  ") << links[i];
    json << "]}\n";

    utils::WriteVisualizationAssets(&sys, dir + "/assets-all.txt");
    utils::WriteVisualizationAssets(&sys, dir + "/assets-selected.txt", [](const ChBody& b) { return b.GetTag() != 9; }, false, " ; ");

    std::ofstream out(dir + "/output.txt");
    out << std::setprecision(17);
    using Format = ChOutput::Format;
    using Mode = ChOutput::Mode;
    for (auto f : {Format::ASCII, Format::HDF5, Format::NONE})
        out << "format " << int(f) << ' ' << ChOutput::GetFormatAsString(f) << '\n';
    for (auto m : {Mode::FRAMES, Mode::SERIES})
        out << "mode " << int(m) << ' ' << ChOutput::GetModeAsString(m) << '\n';
    ChOutput::Settings s;
    out << "settings " << int(s.format) << ' ' << int(s.mode) << ' ' << s.fps << '\n';
    Info(out, s.format, s.mode, s.fps);
    Info(out, Format::ASCII, Mode::SERIES, 1.0 / 3);
    Info(out, Format::HDF5, Mode::FRAMES, 1e7);

    const ChVector3d p(1, 2, 3), v(0.25, -0.5, 4), u(0, 0.6, 0.8), du(0.1, 0.2, 0.3), z(0, 0, 0);
    const ChVector3d d2(1, 0, 0), d3(0, 0, 1);
    auto xyz = make_shared<ChNodeFEAxyz>(p);
    xyz->SetPosDt(v);
    Node(out, "xyz", {p, v}, xyz);
    auto xyzd = make_shared<ChNodeFEAxyzD>(p, u);
    xyzd->SetPosDt(v);
    xyzd->SetSlope1Dt(du);
    Node(out, "xyzD", {p, v, u, du}, xyzd);
    auto xyzdd = make_shared<ChNodeFEAxyzDD>(p, u, d2);
    xyzdd->SetPosDt(v);
    Node(out, "xyzDD", {p, v, u, z, d2, z}, xyzdd);
    auto xyzddd = make_shared<ChNodeFEAxyzDDD>(p, u, d2, d3);
    xyzddd->SetPosDt(v);
    Node(out, "xyzDDD", {p, v, u, z, d2, z, d3, z}, xyzddd);
    Node(out, "xyzP", {p}, make_shared<ChNodeFEAxyzP>(p));
    Node(out, "curv", {u, z, d2, z, d3, z}, make_shared<ChNodeFEAcurv>(u, d2, d3));
    auto rot = make_shared<ChNodeFEAxyzrot>(ChFrame<>(p, QuatFromAngleX(0.4) * QuatFromAngleY(-0.9)));
    rot->SetPosDt(v);
    rot->SetAngVelLocal(ChVector3d(3, -2, 1));
    Node(out, "xyzrot", {}, rot);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out"
