#!/usr/bin/env bash
# Usage: bash blender-names.sh BUILD OUT
# File names of the real postprocess::ChBlender (Chrono::Postprocess) for an empty system,
# read from its private members after each call and checked on disk, and the render path
# that it writes into the assets script, with the working directory written as /work.
#   scene 0: SetBasePath("base/dir"), SetOutputScriptFile("scene"), SetPictureFilebase("shot"),
#            SetFramenumber(3) (ChBlender has no SetOutputDataFilebase); ExportScript, two ExportData,
#            ExportScript (the base path gets a second "/"), ExportData.
#   scene 1: the defaults; ExportScript and ExportData.
#   SetShowCOGs(true, 0.1) then SetShowCOGs(false, 0.5), and whether the assets script with
#   the COGs shown equals the one without (the first line, a time stamp, left out).
# OUT/blender-names.csv rows: scene, kind (0 the assets script, 1 the render path line,
# 2 a frame script, also the one that ExportScript writes) and the path in hexadecimal; then "3,show,size" after each
# SetShowCOGs and "4,equal" for the comparison.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono shared build directory with Chrono_postprocess}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/blender-names.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include "chrono/physics/ChSystemNSC.h"
// The file names are private members: open them for reading (the layout is unchanged).
#define private public
#include "chrono_postprocess/ChBlender.h"
#undef private
using namespace chrono;
using namespace chrono::postprocess;
static std::ofstream csv;
static std::string Read(const std::string& name) {
    std::ifstream f(name);
    std::stringstream s;
    s << f.rdbuf();
    return s.str();
}
static std::string Hex(const std::string& s) {
    std::ostringstream h;
    for (unsigned char c : s)
        h << std::hex << std::setw(2) << std::setfill('0') << (int)c;
    return h.str();
}
static void Row(int scene, int kind, const std::string& path) {
    if (kind != 1 && !std::filesystem::exists(path)) {
        std::cerr << "missing " << path << std::endl;
        std::exit(1);
    }
    csv << scene << ',' << kind << ',' << Hex(path) << '\n';
}
static void Script(int scene, ChBlender& b) {
    b.ExportScript();
    const std::string assets = b.base_path + b.out_script_filename + ".assets.py";
    Row(scene, 0, assets);
    std::istringstream text(Read(assets));
    const std::string cwd = std::filesystem::current_path().string();
    for (std::string line; std::getline(text, line);) {
        if (line.rfind("bpy.context.scene.render.filepath", 0) == 0) {
            line.replace(line.find(cwd), cwd.size(), "/work");
            Row(scene, 1, line);
        }
    }
    // ExportScript ends with ExportData() and then lowers the frame number again
    // (ChBlender.cpp:353-355): the frame script of the current number exists.
    std::ostringstream frame;
    frame << b.base_path << b.out_path << "/" << b.out_data_filename << std::setw(5) << std::setfill('0') << b.framenumber;
    Row(scene, 2, frame.str() + ".py");
}
static void Data(int scene, ChBlender& b) {
    std::ostringstream name;
    name << b.base_path << b.out_path << "/" << b.out_data_filename << std::setw(5) << std::setfill('0') << b.framenumber;
    b.ExportData();
    Row(scene, 2, name.str() + ".py");
}
int main(int argc, char** argv) {
    csv.open(std::string(argv[1]) + "/blender-names.csv");
    csv << std::setprecision(17);
    std::filesystem::current_path(argv[2]);
    ChSystemNSC sys;
    {
        ChBlender b(&sys);
        b.SetBasePath("base/dir");
        b.SetOutputScriptFile("scene");
        b.SetPictureFilebase("shot");
        b.SetFramenumber(3);
        Script(0, b);
        Data(0, b);
        Data(0, b);
        Script(0, b);
        Data(0, b);
    }
    {
        ChBlender b(&sys);
        Script(1, b);
        Data(1, b);
    }
    {
        ChBlender b(&sys);
        b.SetBasePath("cogs_off");
        b.ExportScript();
        b.SetShowCOGs(true, 0.1);
        csv << "3," << b.COGs_show << ',' << b.COGs_size << '\n';
        b.SetShowCOGs(false, 0.5);
        csv << "3," << b.COGs_show << ',' << b.COGs_size << '\n';
        b.SetShowCOGs(true, 0.1);
        b.SetBasePath("cogs_on");
        b.ExportScript();
        auto body = [](const std::string& f) { auto t = Read(f); return t.substr(t.find('\n')); };
        const std::string off = body("cogs_off/exported.assets.py"), on = body("cogs_on/exported.assets.py");
        // The render paths name the two base paths: compare the rest.
        auto strip = [](std::string t, const std::string& dir) {
            for (size_t p = t.find(dir); p != std::string::npos; p = t.find(dir))
                t.erase(p, dir.size());
            return t;
        };
        csv << "4," << (strip(off, "cogs_off") == strip(on, "cogs_on")) << '\n';
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lChrono_postprocess -o "$tmp/reference"
mkdir -p "$tmp/work"
"$tmp/reference" "$out" "$tmp/work" > "$tmp/log" || { cat "$tmp/log"; exit 1; }
