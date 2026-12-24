#!/usr/bin/env bash
# Usage: bash exchange-povray-names.sh BUILD OUT
# ChPovRay files written by the real C++ class (Chrono::Postprocess) with a base path,
# script, picture and data file names, a start frame number, a wireframe thickness and
# custom texts, for a fixed body with two wireframe meshes: a tetrahedron with vertex
# colors and an uncolored strip with a degenerate face and an edge shared by three faces.
# The script is exported, then two frames, the script again (the compiled class extends
# its base path with a second "/") and a third frame. The second scene keeps the default
# names and exports one frame.
#   povray-names-program.csv  the program of chrono_rs::exchange_povray, 17 digits
#   povray-names-files.txt    the files of each scene, each after "// file: <path>" with
#                             the path at which the class opened it, then "// get" with
#                             the settings that the class holds at the end
set -euo pipefail
build=$(realpath "${1:?Provide Chrono shared build directory with Chrono_postprocess}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/exchange-povray-names.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChSystemNSC.h"
// The names that the exporter uses for its files are private members: open them for the
// probe below (the access does not change the layout of the class).
#define private public
#include "chrono_postprocess/ChPovRay.h"
#undef private
using namespace chrono;
using namespace chrono::postprocess;
// Reads the names that the exporter uses for its files.
class Probe : public ChPovRay {
  public:
    using ChPovRay::ChPovRay;
    std::string Base() const { return base_path; }
    std::string Script() const { return out_script_filename; }
    std::string Picture() const { return pic_filename; }
    std::string Data() const { return out_data_filename; }
    unsigned int Frame() const { return framenumber; }
};
static std::string Read(const std::string& name) {
    std::ifstream f(name);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}
static std::string Esc(std::string s) {
    std::string r;
    for (char c : s)
        r += (c == '\n') ? std::string("\\n") : std::string(1, c);
    return r;
}
static std::ofstream program;
static std::ostringstream items;
static std::string text;
static void Mesh(int id, const std::shared_ptr<ChVisualShapeTriangleMesh>& shape, const ChFrame<>& f) {
    auto& program = items;
    program << "shape," << id << ",wiremesh," << f.GetPos().x() << ',' << f.GetPos().y() << ',' << f.GetPos().z() << ',' << f.GetRot().e0()
            << ',' << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3() << ",\n";
    auto m = shape->GetMesh();
    for (auto& v : m->m_vertices)
        program << "vertex," << v.x() << ',' << v.y() << ',' << v.z() << '\n';
    for (auto& c : m->m_colors)
        program << "color," << (double)c.R << ',' << (double)c.G << ',' << (double)c.B << '\n';
    for (auto& f : m->m_face_v_indices)
        program << "face," << f.x() << ',' << f.y() << ',' << f.z() << '\n';
}
static void Frame(Probe& pov, const std::string& work) {
    std::ostringstream name;
    name << "output/" << pov.Data() << std::setw(5) << std::setfill('0') << pov.Frame();
    const std::string path = pov.Base() + name.str();
    program << "data\n";
    pov.ExportData();
    text += "// file: " + path + ".pov\n" + Read(work + "/" + path + ".pov");
    text += "// file: " + path + ".dat\n" + Read(work + "/" + path + ".dat");
}
static void Script(Probe& pov, const std::string& work, const std::string& path) {
    for (std::string ext : {"", ".ini", ".assets"})
        text += "// file: " + path + ext + "\n" + Read(work + "/" + path + ext);
}
static void Get(Probe& pov, const std::string& base) {
    std::ostringstream g;
    g << std::setprecision(17) << "// get\nbase_path," << base << "\nscript_file," << pov.Script() << "\npicture_file," << pov.Picture()
      << "\ndata_file," << pov.Data() << "\nwireframe," << pov.GetWireframeThickness() << "\nscript_text," << Esc(pov.GetCustomPOVcommandsScript())
      << "\ndata_text," << Esc(pov.GetCustomPOVcommandsData()) << "\nframe," << pov.Frame() << '\n';
    text += g.str();
}
int main(int argc, char** argv) {
    const std::string dir = argv[1];
    const std::string work = argv[2];
    program.open(dir + "/povray-names-program.csv");
    program << std::setprecision(17);
    std::filesystem::current_path(work);
    ChSystemNSC sys;
    auto body = chrono_types::make_shared<ChBody>();
    body->SetFixed(true);
    body->SetPos(ChVector3d(0.5, -1, 2));
    body->SetRot(QuatFromAngleY(0.3));
    auto tet = chrono_types::make_shared<ChTriangleMeshConnected>();
    tet->m_vertices = {ChVector3d(0, 0, 0), ChVector3d(1, 0, 0), ChVector3d(0, 1, 0), ChVector3d(0, 0, 1.5)};
    tet->m_colors = {ChColor(1, 0, 0), ChColor(0, 1, 0), ChColor(0, 0, 1), ChColor(0.25f, 0.5f, 0.75f)};
    tet->m_face_v_indices = {ChVector3i(0, 2, 1), ChVector3i(0, 1, 3), ChVector3i(1, 2, 3), ChVector3i(2, 0, 3)};
    auto tet_shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    tet_shape->SetMesh(tet);
    tet_shape->SetWireframe(true);
    body->AddVisualShape(tet_shape);
    auto strip = chrono_types::make_shared<ChTriangleMeshConnected>();
    strip->m_vertices = {ChVector3d(2, 0, 0), ChVector3d(3, 0, 0), ChVector3d(2, 1, 0), ChVector3d(3, 1, 0.25), ChVector3d(2.5, 0.5, 1)};
    strip->m_face_v_indices = {ChVector3i(3, 1, 0), ChVector3i(0, 2, 3), ChVector3i(3, 0, 4), ChVector3i(4, 4, 1)};
    auto strip_shape = chrono_types::make_shared<ChVisualShapeTriangleMesh>();
    strip_shape->SetMesh(strip);
    strip_shape->SetWireframe(true);
    body->AddVisualShape(strip_shape, ChFrame<>(ChVector3d(0, 0.5, 0), QuatFromAngleZ(0.2)));
    sys.AddBody(body);

    // Scene 1: names, base path, frame number, wireframe thickness and texts.
    Probe pov(&sys);
    pov.SetTemplateFile("");
    pov.SetBasePath("base/dir");
    pov.SetOutputScriptFile("scene.pov");
    pov.SetPictureFilebase("shot");
    pov.SetOutputDataFilebase("data");
    pov.SetFramenumber(7);
    pov.SetWireframeThickness(0.025);
    pov.SetCustomPOVcommandsScript("// script text");
    pov.SetCustomPOVcommandsData("// data text\n#declare q = 1;");
    pov.Add(body);
    program << "set,quirks,1\nset,base_path,base/dir\nset,script_file,scene.pov\nset,picture_file,shot\nset,data_file,data\nset,frame,7\n";
    program << "set,wireframe,0.025\nset,script_text,// script text\nset,data_text," << Esc("// data text\n#declare q = 1;") << '\n';
    items << std::setprecision(17) << "items\nitem,1,body,1,0";
    for (auto f : {body->GetFrameRefToAbs(), body->GetFrameCOMToAbs()})
        items << ',' << f.GetPos().x() << ',' << f.GetPos().y() << ',' << f.GetPos().z() << ',' << f.GetRot().e0() << ','
              << f.GetRot().e1() << ',' << f.GetRot().e2() << ',' << f.GetRot().e3();
    items << '\n';
    for (const auto& si : body->GetVisualModel()->GetShapeInstances())
        Mesh(si.shape == tet_shape ? 2 : 3, std::static_pointer_cast<ChVisualShapeTriangleMesh>(si.shape), si.frame);
    program << items.str() << "script\n";
    pov.ExportScript();
    Frame(pov, work);
    Frame(pov, work);
    program << "script\n";
    pov.ExportScript();
    const std::string script_path = pov.Base() + pov.Script();
    Frame(pov, work);
    program << "get\n";
    std::string frames = text;
    text.clear();
    Script(pov, work, script_path);
    text += frames;
    Get(pov, "base/dir");
    std::string scene1 = text;

    // Scene 2: the default names; the compiled default picture name is "picture".
    text.clear();
    Probe plain(&sys);
    plain.SetTemplateFile("");
    plain.Add(body);
    program << "end\nset,quirks,1\n" << items.str() << "script\n";
    plain.ExportScript();
    Frame(plain, work);
    program << "get\n";
    frames = text;
    text.clear();
    Script(plain, work, plain.Script());
    text += frames;
    Get(plain, "");
    program.close();
    std::string files = scene1 + "// end\n" + text;
    // Shape macros are named after addresses: use the program ids.
    for (auto [shape, id] : {std::pair<const void*, int>(tet_shape.get(), 2), std::pair<const void*, int>(strip_shape.get(), 3)}) {
        std::string from = "sh_" + std::to_string((size_t)shape) + "()", to = "sh_" + std::to_string(id) + "()";
        for (size_t p = files.find(from); p != std::string::npos; p = files.find(from, p + to.size()))
            files.replace(p, from.size(), to);
    }
    std::ofstream(dir + "/povray-names-files.txt") << files;
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lChrono_postprocess -o "$tmp/reference"
mkdir -p "$tmp/work"
"$tmp/reference" "$out" "$tmp/work" > "$tmp/log" || { cat "$tmp/log"; exit 1; }
