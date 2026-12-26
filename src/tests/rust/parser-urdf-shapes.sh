#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-urdf-shapes.sh BUILD OUT (shared Chrono_core, liburdfdom-dev)
# OUT/parser-urdf-shapes.csv from the real ChParserURDF: what PopulateSystem attaches to the bodies of
# rust/tests/parser-urdf-shapes.urdf for five sets of settings, the queries, the prints and CustomProcess. The mesh files
# are rust/tests/parser-urdf-shapes.obj and a tetrahedron that this program writes. Rows:
#   case,CASE,METHOD: 0 NSC, 1 SMC. Settings: 0 none; 1 default and arm material; 2 convex hulls and collision
#     visualization; 3 a node cloud for base and slab, a hull for tip, hinge actuated; 4 a second robot in the system of 3.
#   The visual, collision, point and bounds rows are those of the bodies that the parser of the case has added.
#   Case 4 has them also for the bodies of the first robot, named first_NAME, after the second one is added.
#   visual,CASE,BODY,INDEX,KIND,frame (7),dimensions or file and scale,color,texture: KIND 0 box, 1 cylinder, 2 sphere, 3 file.
#   collision,CASE,BODY,INDEX,TYPE,frame (7),dimensions,material: TYPE of ChCollisionShape; the material as friction and
#     restitution, in SMC also young, poisson, kn, gn, kt, gt.
#   point,CASE,BODY,INDEX,POINT,position: the points of a mesh or a hull.
#   bounds,CASE,BODY,box: ChCollisionModel::GetBoundingBox(true) (min, max).
#   geometry,CASE,BODY,boxes,cylinders,spheres,meshes,material (8); then gbox, gcylinder, gsphere and gpoint rows.
#   aabb,CASE,visual box (6),collision box (6).
#   query,CASE,NAME,body tag or -1,link tag or -1,motor,geometry.
#   ends,CASE,JOINT,index of body 1 and of body 2 in the system.
#   text,CASE,KIND,LINE: KIND 0 output of PopulateSystem, 1 bodies in a fresh stream, 2 joints, 3 bodies again,
#     4 the elements that CustomProcess gives, 5 its document after the callback has changed them.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-urdf-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/chrono_parsers" "$tmp/model/parts" "$tmp/model/textures"
sed 's/^@CHRONO_[A-Z]*@$//' "$root/src/chrono_parsers/ChConfigParsers.h.in" > "$tmp/chrono_parsers/ChConfigParsers.h"
cp "$root/rust/tests/parser-urdf-shapes.urdf" "$tmp/model/shapes.urdf"
cp "$root/rust/tests/parser-urdf-shapes.obj" "$tmp/model/wedge.obj"
echo "no mesh" > "$tmp/model/slab.dae"
echo "no image" > "$tmp/model/textures/wood.png"
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotor.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_parsers/urdf/ChParserURDF.h"
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace chrono;
using chrono::parsers::ChParserURDF;
std::ostringstream csv;
std::string dir;
void Put(double x) { csv << ',' << x; }
void Put(const ChVector3d& v) { Put(v.x()), Put(v.y()), Put(v.z()); }
void Put(const ChQuaterniond& q) { Put(q.e0()), Put(q.e1()), Put(q.e2()), Put(q.e3()); }
void Put(const ChFrame<>& f) { Put(f.GetPos()), Put(f.GetRot()); }
void Put(const ChAABB& b) { Put(b.min), Put(b.max); }
void Put(const ChContactMaterialData& m) { for (float x : {m.mu, m.cr, m.Y, m.nu, m.kn, m.gn, m.kt, m.gt}) Put(x); }
// The file names are absolute: write them from the folder of the model.
std::string Name(const std::string& path) { return path.compare(0, dir.size(), dir) == 0 ? path.substr(dir.size()) : path; }
std::string Capture(std::function<void()> print) {
    std::ostringstream text;
    auto old = std::cout.rdbuf(text.rdbuf());
    print();
    std::cout.rdbuf(old);
    return text.str();
}
void Text(int k, int kind, std::string text) {
    for (size_t at; (at = text.find(dir)) != std::string::npos;) text.erase(at, dir.size());
    std::istringstream lines(text);
    for (std::string line; std::getline(lines, line);) csv << "text," << k << ',' << kind << ',' << line << '\n';
}
void Points(int k, const std::string& body, int i, const std::vector<ChVector3d>& points) {
    int n = 0;
    for (const auto& p : points) csv << "point," << k << ',' << body << ',' << i << ',' << n++, Put(p), csv << '\n';
}
void Shapes(int k, const std::string& name, std::shared_ptr<ChBody> body) {
    if (body && body->GetVisualModel()) {
        int i = 0;
        for (const auto& si : body->GetVisualModel()->GetShapeInstances()) {
            csv << "visual," << k << ',' << name << ',' << i++;
            auto Head = [&](int kind) { csv << ',' << kind; Put(si.frame); };
            if (auto s = std::dynamic_pointer_cast<ChVisualShapeBox>(si.shape)) Head(0), Put(s->GetLengths());
            if (auto s = std::dynamic_pointer_cast<ChVisualShapeCylinder>(si.shape)) Head(1), Put(s->GetRadius()), Put(s->GetHeight());
            if (auto s = std::dynamic_pointer_cast<ChVisualShapeSphere>(si.shape)) Head(2), Put(s->GetRadius());
            if (auto s = std::dynamic_pointer_cast<ChVisualShapeModelFile>(si.shape)) Head(3), csv << ',' << Name(s->GetFilename()), Put(s->GetScale());
            if (si.shape->GetNumMaterials()) {
                ChColor c = si.shape->GetColor();
                Put(c.R), Put(c.G), Put(c.B);
                csv << ',' << Name(si.shape->GetTexture());
            }
            csv << '\n';
        }
    }
    if (body && body->GetCollisionModel()) {
        int i = 0;
        for (const auto& si : body->GetCollisionModel()->GetShapeInstances()) {
            csv << "collision," << k << ',' << name << ',' << i << ',' << int(si.shape->GetType());
            Put(si.frame);
            std::vector<ChVector3d> points;
            if (auto s = std::dynamic_pointer_cast<ChCollisionShapeBox>(si.shape)) Put(s->GetLengths());
            if (auto s = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(si.shape)) Put(s->GetRadius()), Put(s->GetHeight());
            if (auto s = std::dynamic_pointer_cast<ChCollisionShapeSphere>(si.shape)) Put(s->GetRadius());
            if (auto s = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(si.shape)) {
                Put(s->GetRadius());
                points = std::dynamic_pointer_cast<ChTriangleMeshConnected>(s->GetMesh())->GetCoordsVertices();
            }
            if (auto s = std::dynamic_pointer_cast<ChCollisionShapeConvexHull>(si.shape)) points = s->GetPoints();
            auto m = si.shape->GetMaterial();
            Put(m->GetStaticFriction()), Put(m->GetRestitution());
            if (auto c = std::dynamic_pointer_cast<ChContactMaterialSMC>(m))
                for (float x : {c->GetYoungModulus(), c->GetPoissonRatio(), c->GetKn(), c->GetGn(), c->GetKt(), c->GetGt()}) Put(x);
            csv << '\n';
            Points(k, name, i++, points);
        }
        csv << "bounds," << k << ',' << name, Put(body->GetCollisionModel()->GetBoundingBox(true)), csv << '\n';
    }
}
void Write(int k, ChParserURDF& parser, ChSystem& sys) {
    const char* links[] = {"base", "arm", "slab", "bare", "tip", "none"};
    const size_t first = sys.GetBodies().size() - 4;
    for (int n = 0; n < 6; n++) {
        const char* name = links[n];
        auto body = n < 4 ? sys.GetBodies()[first + n] : parser.GetChBody(name);
        Shapes(k, name, body);
        auto g = parser.GetCollisionGeometry(name);
        if (g) {
            csv << "geometry," << k << ',' << name << ',' << g->coll_boxes.size() << ',' << g->coll_cylinders.size() << ','
                << g->coll_spheres.size() << ',' << g->coll_meshes.size();
            Put(g->materials.at(0));
            csv << '\n';
            for (auto& s : g->coll_boxes) csv << "gbox," << k << ',' << name, Put(s.pos), Put(s.rot), Put(s.dims), csv << '\n';
            for (auto& s : g->coll_cylinders) csv << "gcylinder," << k << ',' << name, Put(s.pos), Put(s.rot), Put(s.radius), Put(s.length), csv << '\n';
            for (auto& s : g->coll_spheres) csv << "gsphere," << k << ',' << name, Put(s.pos), Put(s.radius), csv << '\n';
            int i = 0;
            for (auto& s : g->coll_meshes) {
                int n = 0;
                for (auto& p : s.trimesh->GetCoordsVertices()) csv << "gpoint," << k << ',' << name << ',' << i << ',' << n++, Put(p), csv << '\n';
                i++;
            }
        }
    }
    if (k == 4)
        for (int n = 0; n < 4; n++) Shapes(k, std::string("first_") + links[n], sys.GetBodies()[n]);
    csv << "aabb," << k, Put(parser.GetVisualizationBoundingBox()), Put(parser.GetCollisionBoundingBox()), csv << '\n';
    for (const char* name : {"base", "arm", "tip", "slab", "bare", "none", "hinge", "weld", "shelf", "rail_of_the_extra_long_bare_link"}) {
        auto body = parser.GetChBody(name);
        auto link = parser.GetChLink(name);
        csv << "query," << k << ',' << name << ',' << (body ? body->GetTag() : -1) << ',' << (link ? link->GetTag() : -1) << ','
            << bool(parser.GetChMotor(name)) << ',' << bool(parser.GetCollisionGeometry(name)) << '\n';
    }
}
// Adds an attribute and a child to each element.
class Marker : public ChParserURDF::CustomProcessor {
  public:
    void Process(tinyxml2::XMLElement& element, ChSystem& system) override {
        tinyxml2::XMLPrinter printer;
        element.Accept(&printer);
        seen += printer.CStr();
        element.SetAttribute("bodies", int(system.GetBodies().size()));
        element.InsertNewChildElement("note")->SetText("a < b & \"c\"");
    }
    std::string seen;
};
int main(int argc, char** argv) {
    csv << std::setprecision(17);
    dir = std::string(argv[1]) + "/";
    const float p[4][3] = {{0, 0, 0}, {0.1f, 0, 0}, {0, 0.2f, 0}, {0, 0, 0.3f}};
    const int f[4][3] = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
    {
        std::ofstream stl(dir + "parts/tetra.stl", std::ios::binary);
        const char head[80] = {};
        const uint32_t n = 4;
        stl.write(head, 80), stl.write((const char*)&n, 4);
        for (auto& t : f) {
            const float normal[3] = {};
            stl.write((const char*)normal, 12);
            for (int i : t) stl.write((const char*)p[i], 12);
            const uint16_t attribute = 0;
            stl.write((const char*)&attribute, 2);
        }
    }
    ChContactMaterialData rubber, ice;
    rubber.mu = 0.9f, rubber.cr = 0.4f, rubber.Y = 3e6f, rubber.nu = 0.45f, rubber.kn = 1e5f, rubber.gn = 30, rubber.kt = 2e4f, rubber.gt = 7;
    ice.mu = 0.05f, ice.cr = 0.1f, ice.Y = 9e9f, ice.nu = 0.33f, ice.kn = 3e5f, ice.gn = 11, ice.kt = 4e4f, ice.gt = 13;
    std::shared_ptr<ChSystem> sys;
    std::vector<std::shared_ptr<ChParserURDF>> parsers;
    std::cout << std::right;
    for (int k = 0; k < 5; k++) {
        if (k < 4) {
            if (k == 1) sys = chrono_types::make_shared<ChSystemSMC>();
            else sys = chrono_types::make_shared<ChSystemNSC>();
        }
        csv << "case," << k << ',' << (k == 1) << '\n';
        auto parser = chrono_types::make_shared<ChParserURDF>(dir + "shapes.urdf");
        parsers.push_back(parser);
        parser->SetRootInitPose(ChFrame<>(ChVector3d(0.1, -0.2, 0.5 + (k == 4)), QuatFromAngleX(0.2) * QuatFromAngleZ(0.4)));
        if (k == 1) parser->SetDefaultContactMaterial(ice), parser->SetBodyContactMaterial("arm", rubber), parser->SetBodyContactMaterial("tip", ChContactMaterialData());
        if (k == 2) parser->SetAllBodiesMeshCollisionType(ChParserURDF::MeshCollisionType::CONVEX_HULL), parser->EnableCollisionVisualization();
        if (k == 3) {
            parser->SetBodyMeshCollisionType("base", ChParserURDF::MeshCollisionType::NODE_CLOUD);
            parser->SetBodyMeshCollisionType("slab", ChParserURDF::MeshCollisionType::NODE_CLOUD);
            parser->SetBodyMeshCollisionType("tip", ChParserURDF::MeshCollisionType::CONVEX_HULL);
            parser->SetJointActuationType("hinge", ChParserURDF::ActuationType::SPEED);
        }
        Text(k, 0, Capture([&]() { parser->PopulateSystem(*sys); }));
        Write(k, *parser, *sys);
        std::cout << std::right;
        Text(k, 1, Capture([&]() { parser->PrintChronoBodies(); }));
        Text(k, 2, Capture([&]() { parser->PrintChronoJoints(); }));
        Text(k, 3, Capture([&]() { parser->PrintChronoBodies(); }));
        for (const auto& link : sys->GetLinks()) {
            auto l = std::dynamic_pointer_cast<ChLink>(link);
            int ends[2] = {-1, -1};
            for (size_t i = 0; i < sys->GetBodies().size(); i++) {
                if (sys->GetBodies()[i].get() == dynamic_cast<ChBody*>(l->GetBody1())) ends[0] = int(i);
                if (sys->GetBodies()[i].get() == dynamic_cast<ChBody*>(l->GetBody2())) ends[1] = int(i);
            }
            csv << "ends," << k << ',' << link->GetName() << ',' << ends[0] << ',' << ends[1] << '\n';
        }
        auto marker = chrono_types::make_shared<Marker>();
        auto document = parser->CustomProcess("gazebo", marker);
        tinyxml2::XMLPrinter printer;
        document->Print(&printer);
        if (k == 0) Text(k, 4, marker->seen), Text(k, 5, printer.CStr());
    }
    std::ofstream(argv[2]) << csv.str();
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$tmp" -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    -I/usr/include/urdfdom -I/usr/include/urdfdom_headers "$tmp/reference.cpp" \
    "$root/src/chrono_parsers/urdf/ChParserURDF.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -lurdfdom_model -lconsole_bridge -ltinyxml2 -o "$tmp/reference"
"$tmp/reference" "$tmp/model" "$out/parser-urdf-shapes.csv" 2>/dev/null
