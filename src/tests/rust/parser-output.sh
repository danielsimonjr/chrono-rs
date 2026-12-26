#!/usr/bin/env bash
# Usage: bash parser-output.sh BUILD OUT (shared Chrono_core and the HDF5 C++ library)
# The part of ChParserYAML that all YAML parsers share: the settings that LoadSimData and
# ReadFrameAcceleration keep, the terminal text of SetOutputDir, PrintOutputFileInfo and
# PrintOutputFileName, the file that WriteOutput opens, the frames that Output and Render
# choose at given times, and the image names. The real class runs in a probe that opens its
# protected members, once per case and process, because Output and Render count their frames in
# static variables. The parser and ChOutput are compiled with CHRONO_HAS_HDF5, so that the HDF5
# branches run.
# CSV: case,key,value. A line break in a value is written as \n and a comma as \c. The key "yaml" holds the text that the case loads. Times are in s.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-output.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
cd "$tmp"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserYAML.h"
#include "chrono/assets/ChVisualSystem.h"
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <sstream>

using namespace chrono;
using namespace chrono::parsers;

class Probe : public ChParserYAML {
  public:
    using ChParserYAML::PrintOutputFileInfo;
    using ChParserYAML::PrintOutputFileName;
    using ChParserYAML::ReadFrameAcceleration;
    void Load(const std::string& text) {
        auto yaml = YAML::Load(text);
        if (yaml["name"])
            m_name = yaml["name"].as<std::string>();
        LoadSimData(yaml);
        if (yaml["simulation"])
            ReadFrameAcceleration(yaml["simulation"]);
    }
    void WriteOutput(int frame, double time) override {
        ChParserYAML::WriteOutput(frame, time);
        frames.push_back(frame);
    }
    void Close() { m_output_db.reset(); }
    const std::string& Dir() const { return m_output_dir; }
    std::vector<int> frames;
};

class Screen : public ChVisualSystem {
  public:
    bool Run() override { return running; }
    void Render() override { count++; }
    void WriteImageToFile(const std::string& name) override { images.push_back(name); }
    bool running = true;
    int count = 0;
    std::vector<std::string> images;
};

std::string name;
void row(const std::string& key, std::string value) {
    for (size_t i = 0; (i = value.find('\n', i)) != std::string::npos; i += 2)
        value.replace(i, 1, "\\n");
    for (size_t i = 0; (i = value.find(',', i)) != std::string::npos; i += 2)
        value.replace(i, 1, "\\c");
    std::printf("%s,%s,%s\n", name.c_str(), key.c_str(), value.c_str());
}
void row(const std::string& key, double value) {
    char text[40];
    std::snprintf(text, sizeof text, "%.17g", value);
    row(key, std::string(text));
}
// The text that a call prints on the terminal, or "error: <message>".
template <class F>
void printed(const std::string& key, F&& call) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    try {
        call();
    } catch (const std::exception& e) {
        text.str(std::string("error: ") + e.what());
    }
    std::cout.rdbuf(old);
    row(key, text.str());
}
void vec(const std::string& key, const ChVector3d& v) {
    row(key + ".x", v.x());
    row(key + ".y", v.y());
    row(key + ".z", v.z());
}
void settings(const std::string& at, Probe& p) {
    row(at + "OutputEnabled", p.OutputEnabled());
    row(at + "GetOutputFormat", ChOutput::GetFormatAsString(p.GetOutputFormat()));
    row(at + "GetOutputMode", ChOutput::GetModeAsString(p.GetOutputMode()));
    row(at + "GetOutputFPS", p.GetOutputFPS());
    row(at + "VisualizationEnabled", p.VisualizationEnabled());
    row(at + "GetRenderFPS", p.GetRenderFPS());
    row(at + "GetCameraVerticalDir", p.GetCameraVerticalDir() == CameraVerticalDir::Y ? "Y" : "Z");
    vec(at + "GetCameraLocation", p.GetCameraLocation());
    vec(at + "GetCameraTarget", p.GetCameraTarget());
    row(at + "EnableShadows", p.EnableShadows());
    row(at + "WriteImages", p.WriteImages());
    row(at + "GetImageDir", p.GetImageDir());
    row(at + "GetName", p.GetName());
    row(at + "output_dir", p.Dir());
    vec(at + "GetFrameAccelerationDirection", p.GetFrameAccelerationDirection());
    auto f = p.GetFrameAcceleration();
    row(at + "GetFrameAcceleration", bool(f));
    if (f)
        for (double t : {0., 0.3, 1.25})
            row(at + "GetFrameAcceleration(" + std::to_string(t) + ")", f->GetVal(t));
}

// Times (s) of the calls: uneven steps, a jump over several frames and a step back.
const double times[] = {0, 0.004, 0.0125, 0.02, 0.05, 0.05, 0.05, 0.3, 0.31, 0.32, 0.1, 0.33, 2, 2.5};

void frames(const std::string& at, Probe& p) {
    Screen screen;
    int i = 0;
    for (double t : times) {
        auto before = p.frames.size();
        int count = screen.count;
        auto images = screen.images.size();
        p.Output(t);
        screen.running = i != 9;
        bool go = p.Render(screen, t);
        auto key = at + std::to_string(i++);
        row(key + ".time", t);
        row(key + ".Output", p.frames.size() > before ? p.frames.back() : -1);
        row(key + ".Render", go);
        row(key + ".rendered", screen.count - count);
        row(key + ".image", screen.images.size() > images ? screen.images.back() : "");
    }
}

int main(int argc, char** argv) {
    name = argv[1];
    std::string text = argv[2];
    Probe p;
    if (text.empty())
        settings("", p);
    row("yaml", text);
    p.Load(text);
    settings("loaded.", p);
    printed("quiet.SetOutputDir", [&] { p.SetOutputDir("."); });
    settings("quiet.", p);
    p.SetVerbose(true);
    std::filesystem::create_directory("run");
    printed("missing.SetOutputDir", [&] { p.SetOutputDir("no/such"); });
    printed("SetOutputDir", [&] { p.SetOutputDir("run"); });
    row("images", std::filesystem::is_directory("run/images"));
    settings("set.", p);
    printed("PrintOutputFileInfo", [&] { p.PrintOutputFileInfo(); });
    printed("PrintOutputFileName", [&] { p.PrintOutputFileName("Files of part 2: ", "part_2"); });
    frames("frame.", p);
    p.Close();
    std::string files;
    for (const auto& e : std::filesystem::directory_iterator("run"))
        if (e.is_regular_file())
            files += e.path().string();
    row("WriteOutput", files);
    // The next parser of the same process goes on with the frame counters of the first one.
    Probe q;
    q.Load(text);
    frames("second.", q);
}
CPP
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n#ifndef CHRONO_HAS_HDF5\n#define CHRONO_HAS_HDF5\n#endif\n' > settings.h
flags=(-std=c++17 -g0 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen" $(pkg-config --cflags hdf5) -include "$PWD/settings.h")
# The sources do not depend on each other: compile them side by side.
printf '%s\n' "$yaml"/src/*.cpp | xargs -P "$(nproc)" -n 8 "$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$yaml/include" -I"$yaml/src" -c
printf '%s\n' "$root"/src/chrono/input_output/{ChUtilsYAML,ChOutput,ChOutputHDF5}.cpp "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" \
    "$root/src/chrono/assets/ChVisualSystem.cpp" reference.cpp | xargs -P "$(nproc)" -n 1 "$compiler" "${flags[@]}" -c
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core $(pkg-config --libs-only-L hdf5) -lhdf5_cpp -lhdf5 -o reference
run() {
    mkdir "$1"
    (cd "$1" && ../reference "$1" "$2" 2>/dev/null) >> "$out/parser-output.csv"
}
: > "$out/parser-output.csv"
run default ''
run ascii 'name: rover
output:
  format: ascii
  mode: series
  fps: 80
visualization:
  render_fps: 40
  enable_shadows: false
  camera:
    vertical: y
    location: [1.5, -2, 3]
    target: [0.25, 0, -1]
  output:
    save_images: true
    image_type: "png"
simulation:
  frame_acceleration:
    direction: [3, 0, -4]
    function:
      type: SINE
      amplitude: 2.5
      frequency: 0.75
      phase: 30
      shift: 0.5'
run hdf5 'name: arm
output:
  format: HDF5
  fps: 7.5
visualization:
  render_fps: 1000
  output:
    save_images: false'
run frames 'name: "a b"
output:
  format: ASCII
  mode: frames
visualization:
  output:
    save_images: true'
run none 'output:
  format: text
  fps: 20'
run zero 'output:
  format: ASCII
  fps: 0
visualization:
  render_fps: 0
  output:
    save_images: true'
