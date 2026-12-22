#!/usr/bin/env bash
# Usage: bash exchange-povray.sh BUILD OUT
# ChPovRay files written by the real C++ class (Chrono::Postprocess) for a scene with
# spheres, an ellipsoid, a rotated and shifted cylinder, boxes, a colored triangle mesh, a
# shared shape, a texture, custom commands, a body camera, a particle cloud, a link with
# frames and resting contacts, exported as a script and two frames. Items are listed in
# the iteration order of the exporter's unordered_set, reproduced by a mirror set:
#   povray-program.csv  the scene state that the exporter reads, 17 digits
#   povray-files.txt    every file, each after a line "// file: <name>", with object
#                       addresses replaced by the ids of the program
set -euo pipefail
build=$(realpath "${1:?Provide Chrono shared build directory with Chrono_postprocess}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/exchange-povray.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <filesystem>
#include <unordered_set>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/assets/ChCamera.h"
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeEllipsoid.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChParticleCloud.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono_postprocess/ChPovRay.h"

using namespace chrono;
using namespace chrono::postprocess;

static std::ofstream program;
static std::map<size_t, int> ids;  // object address -> program id
static int next_id = 1;

static int Id(const void* p) {
    auto it = ids.find((size_t)p);
    if (it != ids.end())
        return it->second;
    ids[(size_t)p] = next_id;
    return next_id++;
}
static std::string Esc(std::string s) {
    std::string r;
    for (char c : s)
        r += (c == '\n') ? std::string("\\n") : std::string(1, c);
    return r;
}
static void F(const ChFrame<>& f) {
    program << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << f.GetPos().z() << ',' << f.GetRot().e0() << ','
            << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3();
}
static void V(const ChVector3d& v) { program << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void C(const ChColor& c) { program << ',' << (double)c.R << ',' << (double)c.G << ',' << (double)c.B; }

static std::map<size_t, std::string> commands;

static void Item(const std::shared_ptr<ChPhysicsItem>& item) {
    auto vis = item->GetVisualModel();
    std::string kind = "other";
    if (std::dynamic_pointer_cast<ChBody>(item)) kind = "body";
    else if (std::dynamic_pointer_cast<ChParticleCloud>(item)) kind = "particles";
    else if (std::dynamic_pointer_cast<ChLinkMateGeneric>(item)) kind = "link";
    program << "item," << Id(item.get()) << ',' << kind << ',' << (vis ? 1 : 0) << ",0";
    if (auto b = std::dynamic_pointer_cast<ChBody>(item)) {
        F(b->GetFrameRefToAbs());
        F(b->GetFrameCOMToAbs());
    } else if (auto p = std::dynamic_pointer_cast<ChParticleCloud>(item)) {
        program << ',' << p->GetNumParticles();
        for (unsigned int i = 0; i < p->GetNumParticles(); i++)
            F(ChFrame<>(p->Particle(i).GetCoordsys()));
    } else if (auto l = std::dynamic_pointer_cast<ChLinkMateGeneric>(item)) {
        program << ",1";
        F(l->GetFrame1Rel() >> *l->GetBody1());
        F(l->GetFrame2Rel() >> *l->GetBody2());
    }
    program << '\n';
    if (vis) {
        for (const auto& si : vis->GetShapeInstances()) {
            for (const auto& m : si.shape->GetMaterials()) {
                program << "material," << Id(m.get());
                C(m->GetDiffuseColor());
                // The exporter makes the texture path absolute: the working directory reads /textures.
                program << ',' << (double)m->GetOpacity() << ',' << (m->GetKdTexture().empty() ? "" : "/textures/" + m->GetKdTexture()) << '\n';
            }
        }
        for (const auto& si : vis->GetShapeInstances()) {
            const auto& s = si.shape;
            std::string k = "other";
            std::ostringstream p;
            p << std::setprecision(17);
            if (auto x = std::dynamic_pointer_cast<ChVisualShapeSphere>(s)) { k = "sphere"; p << ',' << x->GetRadius(); }
            else if (auto x = std::dynamic_pointer_cast<ChVisualShapeEllipsoid>(s)) { k = "ellipsoid"; auto a = x->GetSemiaxes(); p << ',' << a.x() << ',' << a.y() << ',' << a.z(); }
            else if (auto x = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s)) { k = "cylinder"; p << ',' << x->GetRadius() << ',' << x->GetHeight(); }
            else if (auto x = std::dynamic_pointer_cast<ChVisualShapeBox>(s)) { k = "box"; auto a = x->GetHalflengths(); p << ',' << a.x() << ',' << a.y() << ',' << a.z(); }
            else if (std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s)) k = "mesh";
            program << "shape," << Id(s.get()) << ',' << k;
            F(si.frame);
            program << ',';
            for (size_t i = 0; i < s->GetMaterials().size(); i++)
                program << (i ? " " : "") << Id(s->GetMaterials()[i].get());
            program << p.str() << '\n';
            if (auto x = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s)) {
                auto m = x->GetMesh();
                for (auto& q : m->m_vertices) { program << "vertex"; V(q); program << '\n'; }
                for (auto& q : m->m_normals) { program << "normal"; V(q); program << '\n'; }
                for (auto& q : m->m_UV) program << "uv," << q.x() << ',' << q.y() << '\n';
                for (auto& q : m->m_colors) { program << "color"; C(q); program << '\n'; }
                for (auto& q : m->m_face_v_indices) program << "face," << q.x() << ',' << q.y() << ',' << q.z() << '\n';
                for (auto& q : m->m_face_n_indices) program << "nface," << q.x() << ',' << q.y() << ',' << q.z() << '\n';
                for (auto& q : m->m_face_uv_indices) program << "uvface," << q.x() << ',' << q.y() << ',' << q.z() << '\n';
            }
        }
    }
    for (const auto& cam : item->GetCameras()) {
        program << "camera";
        V(cam->GetPosition()); V(cam->GetAimPoint()); V(cam->GetUpVector());
        program << ',' << cam->GetAngle() << ',' << cam->IsOrthographic() << '\n';
    }
    auto c = commands.find((size_t)item.get());
    if (c != commands.end())
        program << "commands," << Esc(c->second) << '\n';
}

class Reporter : public ChContactContainer::ReportContactCallback {
  public:
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double eff_radius,
                         const ChVector3d& forces, const ChVector3d& torques, ChContactable* a, ChContactable* b, int offset) override {
        program << "contact";
        V(pA);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                program << ',' << plane(i, j);
        V(forces);
        program << '\n';
        return true;
    }
};

static std::string Read(const std::string& name) {
    std::ifstream f(name);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    const std::string work = argv[2];
    program.open(dir + "/povray-program.csv");
    program << std::setprecision(17);
    std::filesystem::current_path(work);

    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();

    auto red = chrono_types::make_shared<ChVisualMaterial>();
    red->SetDiffuseColor(ChColor(0.9f, 0.1f, 0.2f));
    red->SetOpacity(0.75f);
    auto tex = chrono_types::make_shared<ChVisualMaterial>();
    std::ofstream(work + "/grid.jpg") << "jpg";
    tex->SetKdTexture("grid.jpg");
    auto blue = chrono_types::make_shared<ChVisualMaterial>();
    blue->SetDiffuseColor(ChColor(0.1f, 0.3f, 1.0f));

    auto ground = chrono_types::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->EnableCollision(true);
    ground->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(mat, 4, 0.5, 4), ChFrame<>(ChVector3d(0, -0.25, 0)));
    auto ground_box = chrono_types::make_shared<ChVisualShapeBox>(4, 0.5, 4);
    ground_box->AddMaterial(blue);
    ground->AddVisualShape(ground_box, ChFrame<>(ChVector3d(0, -0.25, 0)));
    sys.AddBody(ground);

    auto ball = chrono_types::make_shared<ChBody>();
    ball->SetPos(ChVector3d(0.5, 0.199, 0.25));
    ball->EnableCollision(true);
    ball->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(mat, 0.2));
    auto sphere = chrono_types::make_shared<ChVisualShapeSphere>(0.2);
    sphere->AddMaterial(tex);
    ball->AddVisualShape(sphere);
    sys.AddBody(ball);

    auto arm = chrono_types::make_shared<ChBodyAuxRef>();
    arm->SetFrameCOMToRef(ChFrame<>(ChVector3d(0.3, 0, 0), QUNIT));
    arm->SetFrameRefToAbs(ChFrame<>(ChVector3d(-1, 1.5, 0.125), QuatFromAngleY(0.4)));
    arm->SetFixed(true);
    auto ell = chrono_types::make_shared<ChVisualShapeEllipsoid>(0.3, 0.2, 0.1);
    ell->AddMaterial(red);
    arm->AddVisualShape(ell, ChFrame<>(ChVector3d(0.1, 0.2, 0.3)));
    auto cyl = chrono_types::make_shared<ChVisualShapeCylinder>(0.05, 0.8);
    cyl->AddMaterial(red);
    cyl->AddMaterial(blue);
    arm->AddVisualShape(cyl, ChFrame<>(ChVector3d(0.4, 0, 0), QuatFromAngleX(CH_PI_2)));
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    mesh->m_vertices = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1e-5}};
    mesh->m_normals = {{0, 0, 1}, {0.6, 0, 0.8}};
    mesh->m_UV = {{0, 0}, {1, 0}, {0, 1}};
    mesh->m_colors = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0.5f, 0.5f, 0.5f}};
    mesh->m_face_v_indices = {{0, 1, 2}, {0, 2, 3}};
    mesh->m_face_n_indices = {{0, 0, 0}, {1, 1, 1}};
    mesh->m_face_uv_indices = {{0, 1, 2}};
    auto mesh_shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    mesh_shape->SetMesh(mesh);
    arm->AddVisualShape(mesh_shape);
    auto cam = chrono_types::make_shared<ChCamera>();
    cam->SetPosition(ChVector3d(0, 1, -3));
    cam->SetAimPoint(ChVector3d(0.5, 0, 0));
    cam->SetAngle(45);
    cam->SetOrthographic(true);
    arm->AddCamera(cam);
    sys.AddBody(arm);

    // A second body sharing the ellipsoid; a body without a visual model.
    auto twin = chrono_types::make_shared<ChBody>();
    twin->SetPos(ChVector3d(2, 0.5, -1));
    twin->SetFixed(true);
    twin->AddVisualShape(ell);
    sys.AddBody(twin);
    auto bare = chrono_types::make_shared<ChBody>();
    bare->SetFixed(true);
    sys.AddBody(bare);

    auto cloud = chrono_types::make_shared<ChParticleCloud>();
    cloud->AddParticle(ChCoordsys<>(ChVector3d(1, 2, 3)));
    cloud->AddParticle(ChCoordsys<>(ChVector3d(-1, 0.5, 0), QuatFromAngleZ(0.3)));
    cloud->AddParticle(ChCoordsys<>(ChVector3d(0, 1e-6, 123456789)));
    cloud->SetFixed(true);
    auto grain = chrono_types::make_shared<ChVisualShapeSphere>(0.01);
    cloud->AddVisualShape(grain);
    sys.Add(cloud);

    auto link = chrono_types::make_shared<ChLinkMateGeneric>(true, true, true, true, true, true);
    link->Initialize(arm, twin, ChFrame<>(ChVector3d(0.5, 1, 0), QuatFromAngleZ(0.2)));
    link->AddVisualShape(chrono_types::make_shared<ChVisualShapeSphere>(0.03));
    sys.AddLink(link);

    ChPovRay pov(&sys);
    std::ofstream(work + "/template.pov") << "// Header comment\n#version 3.7;\n\n#declare a = 1;  \n";
    pov.SetTemplateFile(work + "/template.pov");
    pov.SetPictureSize(640, 480);
    pov.SetAntialiasing(true, 3, 0.25);
    pov.SetCamera(ChVector3d(1, 2, -5), ChVector3d(0, 0.5, 0), 35);
    pov.SetLight(ChVector3d(-2, 4, -3), ChColor(0.8f, 0.7f, 0.6f), false);
    pov.SetBackground(ChColor(0.2f, 0.3f, 0.4f));
    pov.SetAmbientLight(ChColor(0.5f, 0.5f, 0.5f));
    pov.SetShowCOGs(true, 0.07);
    pov.SetShowFrames(true, 0.11);
    pov.SetShowLinks(true, 0.2);
    pov.SetShowContacts(true, ChPovRay::ContactSymbol::SPHERE_SCALERADIUS, 0.02, 0.003, 0.5, false, 1, 20);
    pov.SetCustomPOVcommandsScript("light_source { <0,10,0> color White }");
    pov.SetCustomPOVcommandsData("// frame data\n#declare k = 2;");
    commands[(size_t)arm.get()] = "texture { Chrome }\nscale 1.1";
    pov.SetCustomCommands(arm, commands[(size_t)arm.get()]);
    std::vector<std::shared_ptr<ChPhysicsItem>> items = {ground, ball, arm, twin, bare, cloud, link};
    // ChPovRay keeps its items in an unordered_set: a mirror with the same insertions
    // iterates in the same order.
    std::unordered_set<std::shared_ptr<ChPhysicsItem>> mirror;
    for (auto& i : items) {
        pov.Add(i);
        mirror.insert(i);
        Id(i.get());
    }

    program << "set,template," << Esc(Read(work + "/template.pov")) << "\nset,quirks,1\n";
    program << "set,picture,640,480\nset,antialias,1,3,0.25\nset,camera,1,2,-5,0,0.5,0,35,0\n";
    program << "set,light,-2,4,-3," << (double)0.8f << ',' << (double)0.7f << ',' << (double)0.6f << ",0\n";
    program << "set,background," << (double)0.2f << ',' << (double)0.3f << ',' << (double)0.4f << '\n';
    program << "set,ambient,0.5,0.5,0.5\nset,cogs,1,0.07\nset,frames,1,0.11\nset,links,1,0.2\n";
    program << "set,contacts,1,3,0.02,0.003,0.5,0,1,20\n";
    program << "set,script_text,light_source { <0,10,0> color White }\nset,data_text," << Esc("// frame data\n#declare k = 2;") << '\n';
    auto dump = [&]() {
        program << "items\n";
        for (auto& i : mirror)
            Item(i);
    };
    dump();
    program << "script\n";
    pov.ExportScript();
    for (int frame = 0; frame < 2; frame++) {
        sys.DoStepDynamics(0.01);
        if (frame == 1) {
            // A body created during the simulation adds its shape to the asset file.
            auto late = chrono_types::make_shared<ChBody>();
            late->SetPos(ChVector3d(3, 3, 3));
            late->SetFixed(true);
            late->AddVisualShape(chrono_types::make_shared<ChVisualShapeBox>(0.1, 0.2, 0.3), ChFrame<>(ChVector3d(0, 0.1, 0), QuatFromAngleX(0.5)));
            sys.AddBody(late);
            pov.Add(late);
            mirror.insert(late);
            Id(late.get());
        }
        dump();
        auto reporter = chrono_types::make_shared<Reporter>();
        sys.GetContactContainer()->ReportAllContacts(reporter);
        program << "data\n";
        pov.ExportData();
    }
    program.close();

    // Concatenate the files and replace addresses by program ids.
    std::string text;
    for (std::string f : {std::string("render_frames.pov"), std::string("render_frames.pov.ini"), std::string("render_frames.pov.assets")})
        text += "// file: " + f + "\n" + Read(work + "/" + f);
    for (std::string n : {std::string("output/state00000"), std::string("output/state00001")}) {
        text += "// file: " + n + ".pov\n" + Read(work + "/" + n + ".pov");
        text += "// file: " + n + ".dat\n" + Read(work + "/" + n + ".dat");
        text += "// file: " + n + ".contacts\n" + Read(work + "/" + n + ".contacts");
    }
    for (const auto& [address, id] : ids) {
        for (std::string prefix : {"sh_", "mt_", "cm_"}) {
            std::string from = prefix + std::to_string(address) + "()", to = prefix + std::to_string(id) + "()";
            for (size_t p = text.find(from); p != std::string::npos; p = text.find(from, p + to.size()))
                text.replace(p, from.size(), to);
        }
    }
    const std::string abs = std::filesystem::absolute("grid.jpg").string(), fixed = "/textures/grid.jpg";
    for (size_t p = text.find(abs); p != std::string::npos; p = text.find(abs, p + fixed.size()))
        text.replace(p, abs.size(), fixed);
    std::ofstream(dir + "/povray-files.txt") << text;
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lChrono_postprocess -o "$tmp/reference"
mkdir -p "$tmp/work"
"$tmp/reference" "$out" "$tmp/work" > "$tmp/log" || { cat "$tmp/log"; exit 1; }
