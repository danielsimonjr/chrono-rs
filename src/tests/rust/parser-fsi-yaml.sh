#!/usr/bin/env bash
# Usage: bash parser-fsi-yaml.sh BUILD OUT (Chrono_core with FEA)
# What the real ChParserCfdYAML, ChParserSphYAML, ChParserTdpfYAML and ChParserFsiYAML do after they read their files, against
# the stand-in Chrono::FSI headers of fsi-standin.sh, whose classes record each call and all its arguments. Nothing of a
# fluid is computed here. The files are those of data/yaml/fsi, the fluid files that rust/tests/parser-fluid-yaml.list marks
# ok or quirks, and the sections of rust/tests/parser-fsi-scenes.txt (files data/yaml/fsi/X, rust/tests/X and scenes/X below).
# Rows of
#   file,path,value
# in OUT/parser-fsi-yaml.csv, numbers with 17 significant digits:
#   type                         the value of ReadFluidSystemType, or "refused"
#   calls.NNN.NAME[.ARGUMENT]    call NNN of CreateFsiProblemSPH(true), CreateFsiSystemTDPF(true) or CreateFsiSystem
#   calls.error                  what() of the exception that ended them
#   get.NAME                     whether the getter gives the object that the calls made
#   output.*                     a wrapper of scenes/ in a process of its own: OutputEnabled, VisualizationEnabled, SetOutputDir of a
#                                missing and of a present folder (its text and the folders that it makes), then per call k of
#                                Output(time) the frames that WriteOutput of the two phases got (-1 none), and the folders (0) and files (1) with their lines.
#                                The multibody system alone takes ten steps of 0.1 ms before each call. output.second.* are the
#                                frames of a second parser of the same file in the same process.
# GetType and GetFluidSystemType are not compared: no constructor sets m_type (ChParserCfdYAML.h:63).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-fsi-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
here=$(realpath "$(dirname "$0")")
cd "$tmp"
source "$here/fsi-standin.sh"
fsi_standin "$root/src/chrono_fsi"

cat > reference.cpp <<'CPP'
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#define private public
#define protected public
#include "chrono_parsers/yaml/ChParserFsiYAML.h"
#include "chrono_parsers/yaml/ChParserSphYAML.h"
#include "chrono_parsers/yaml/ChParserTdpfYAML.h"
#undef private
#undef protected
#include "chrono/core/ChDataPath.h"

using namespace chrono;
using namespace chrono::parsers;
namespace files = std::filesystem;

static std::ofstream csv;
static std::string label;
static void put(const std::string& path, const std::string& value) { csv << label << ',' << path << ',' << value << '\n'; }
static void put(const std::string& path, double value) { put(path, num(value)); }

static void calls(const std::string& kind, const std::string& file) {
    record().r.clear();
    bool made = false;
    std::vector<std::pair<std::string, bool>> get;
    std::string error;
    try {
        if (kind == "sph") {
            ChParserSphYAML p(file);
            auto problem = p.CreateFsiProblemSPH();
            get = {{"fsi_system", p.GetFsiSystem() == problem->GetFsiSystemSPH()},
                   {"fluid_system", p.GetFluidSystem() == problem->GetFluidSystemSPH()},
                   {"fluid_system_sph", p.GetFluidSystemSPH() == problem->GetFluidSystemSPH()}};
        } else if (kind == "tdpf") {
            ChParserTdpfYAML p(file);
            bool before = !p.GetFsiSystem() && !p.GetFluidSystem() && !p.GetFluidSystemTDPF();
            auto system = p.CreateFsiSystemTDPF();
            get = {{"null_before", before},
                   {"fsi_system", p.GetFsiSystem() == system},
                   {"fluid_system", p.GetFluidSystem() && p.GetFluidSystem() == p.GetFluidSystemTDPF()}};
        } else {
            ChParserFsiYAML p(file);
            bool before = !p.GetFsiSystem() && !p.GetFluidSystem() && !p.GetMultibodySystem();
            record().r.clear();
            p.CreateFsiSystem();
            get = {{"null_before", before},
                   {"fsi_system", p.GetFsiSystem() && p.GetFsiSystem() == p.GetCfdParser().GetFsiSystem()},
                   {"fluid_system", p.GetFluidSystem() && p.GetFluidSystem() == p.GetCfdParser().GetFluidSystem()},
                   {"multibody_system", p.GetMultibodySystem() && p.GetFsiSystem()->m_sys == p.GetMultibodySystem().get()}};
        }
    } catch (const std::exception& e) {
        error = e.what();
    }
    for (auto& row : record().r)
        put("calls." + row.first, row.second);
    if (!error.empty())
        put("calls.error", error);
    for (auto& g : get)
        put("get." + g.first, g.second ? 1 : 0);
}

// The parsers of the two phases with a record of the frames that they are asked to write.
static int frames[2];
struct Bodies : ChParserMbsYAML {
    using ChParserMbsYAML::ChParserMbsYAML;
    void WriteOutput(int frame, double time) override {
        frames[0] = frame;
        ChParserMbsYAML::WriteOutput(frame, time);
    }
};
template <class P>
struct Fluid : P {
    using P::P;
    void WriteOutput(int frame, double time) override {
        frames[1] = frame;
        P::WriteOutput(frame, time);
    }
};

static std::string printed(const std::function<void()>& f) {
    std::ostringstream text;
    auto* old = std::cout.rdbuf(text.rdbuf());
    f();
    std::cout.rdbuf(old);
    auto s = text.str();
    std::replace(s.begin(), s.end(), '\n', '|');
    return s;
}

static void open(ChParserFsiYAML& p, const std::string& folder, bool sph) {
    auto file = [&](const std::string& key) { return folder + "/" + YAML::LoadFile(folder + "/" + label.substr(label.rfind('/') + 1))[key].as<std::string>(); };
    p.m_parserMBS = std::make_shared<Bodies>(file("mbs"));
    if (sph)
        p.m_parserCFD = std::make_shared<Fluid<ChParserSphYAML>>(file("fluid"));
    else
        p.m_parserCFD = std::make_shared<Fluid<ChParserTdpfYAML>>(file("fluid"));
    p.CreateFsiSystem();
}

static void output(const std::string& scenes, bool sph) {
    const double times[] = {0, 0, 0.02, 0.04, 0.05, 0.1, 0.35, 0.35, 0.36, 0.2, 1, 1, 1};
    auto file = scenes + "/" + label.substr(label.rfind('/') + 1);
    {
        ChParserFsiYAML p(file);
        open(p, scenes, sph);
        put("output.enabled", p.OutputEnabled());
        put("output.visualization", p.VisualizationEnabled());
        std::string refused;
        try {
            p.SetOutputDir("missing");
        } catch (const std::exception& e) {
            refused = e.what();
        }
        put("output.missing", refused);
        files::remove_all("missing");
        files::create_directory("run");
        p.m_verbose = p.m_parserMBS->m_verbose = p.m_parserCFD->m_verbose = true;
        put("output.text", printed([&] { p.SetOutputDir("run"); }));
        p.m_verbose = p.m_parserMBS->m_verbose = p.m_parserCFD->m_verbose = false;
        int k = 0;
        for (double t : times) {
            frames[0] = frames[1] = -1;
            for (int i = 0; i < 10; i++)
                p.GetMultibodySystem()->DoStepDynamics(1e-4);
            p.Output(t);
            put("output." + std::to_string(k) + ".mbs", frames[0]);
            put("output." + std::to_string(k++) + ".fluid", frames[1]);
        }
    }
    std::vector<std::string> all;
    for (auto& e : files::recursive_directory_iterator("run"))
        all.push_back(e.path().string() + (e.is_directory() ? "/" : ""));
    std::sort(all.begin(), all.end());
    for (auto& name : all) {
        put("output.files." + name, name.back() == '/' ? 0 : 1);
        if (name.back() == '/')
            continue;
        std::ifstream in(name);
        std::string line;
        for (int k = 0; std::getline(in, line); k++)
            put("output.lines." + name + "." + std::to_string(k), line);
    }
    files::remove_all("run");
    files::create_directory("run");
    ChParserFsiYAML p(file);
    open(p, scenes, sph);
    p.SetOutputDir("run");
    int k = 0;
    for (double t : times) {
        frames[0] = frames[1] = -1;
        p.Output(t);
        put("output.second." + std::to_string(k) + ".mbs", frames[0]);
        put("output.second." + std::to_string(k++) + ".fluid", frames[1]);
    }
    files::remove_all("run");
}

int main(int argc, char** argv) {
    // reference CSV output SCENES LABEL sph|tdpf, or CSV calls (KIND LABEL FILE)...
    SetChronoDataPath("");
    csv.open(argv[1], std::ios::app);
    std::cerr.setstate(std::ios_base::failbit);
    if (std::string(argv[2]) == "output") {
        label = argv[4];
        output(argv[3], std::string(argv[5]) == "sph");
        return 0;
    }
    for (int a = 3; a + 2 < argc; a += 3) {
        std::string kind = argv[a], file = argv[a + 2];
        label = argv[a + 1];
        if (kind != "fsi") {
            try {
                put("type", (double)(int)ChParserCfdYAML::ReadFluidSystemType(file));
            } catch (const std::exception& e) {
                put("type", "refused");
            }
        }
        if (kind != "type")
            calls(kind, file);
    }
    return 0;
}
CPP

flags=(-std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -w
    -I"$tmp/standin" -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
# ChConfig.h undefines the modules that the build does not have.
{
    echo '#include "chrono/ChConfig.h"'
    for m in CHRONO_HAS_YAML CHRONO_FEA CHRONO_FSI_SPH CHRONO_FSI_TDPF; do printf '#undef %s\n#define %s\n' "$m" "$m"; done
} > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h")
parsers="$root/src/chrono_parsers/yaml"
printf '%s\0' "$yaml"/src/*.cpp "$parsers"/ChParser{,Mbs,Cfd,Sph,Tdpf,Fsi}YAML.cpp "$PWD/sph_standin.cpp" "$PWD/reference.cpp" |
    xargs -0 -P "$(nproc)" -n 1 "$compiler" "${flags[@]}" -I"$yaml/src" -c
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference

mkdir scenes
awk -v dir=scenes '/^=== /{file = dir "/" $2; next} {print > file}' "$root/rust/tests/parser-fsi-scenes.txt"
: > scenes/sphere.h5 # the parser asks only whether the file exists
args=()
add() { args+=("$1" "$2" "$3"); }
for f in "$root"/data/yaml/fsi/*/fsi_*.yaml; do add fsi "${f#"$root"/}" "$f"; done
for f in "$root"/data/yaml/fsi/*/sph{,_cfd,_crm}.yaml; do [ -e "$f" ] && add sph "${f#"$root"/}" "$f"; done
for f in "$root"/data/yaml/fsi/*/tdpf.yaml; do add tdpf "${f#"$root"/}" "$f"; done
# Copies of the fluid files, beside which stand the empty data files that they name; a name without data_path is one of the current folder.
mkdir -p fluid/rust/tests fluid/fsi-tdpf/oswec fluid/waves
cp "$root"/rust/tests/parser-fluid-*.yaml fluid/rust/tests/
: > fluid/fsi-tdpf/oswec/oswec.h5
: > fluid/waves/eta.csv
: > a.h5
: > sphere.h5
while read -r kind mode name; do
    if [ -n "$kind" ] && [ "$mode" != error ]; then add "$kind" "rust/tests/$name" "fluid/rust/tests/$name"; fi
done < "$root/rust/tests/parser-fluid-yaml.list"
for f in both mbs_only fluid_only neither meshes shaken unset; do add fsi "scenes/$f.yaml" "scenes/$f.yaml"; done
for f in sph sph_quiet sph_unset; do add sph "scenes/$f.yaml" "scenes/$f.yaml"; done
add tdpf scenes/tdpf.yaml scenes/tdpf.yaml
for f in other_fluid no_type lower_case absent; do add type "scenes/$f.yaml" "scenes/$f.yaml"; done
csv="$PWD/parser-fsi-yaml.csv"
./reference "$csv" calls "${args[@]}"
for f in "both sph" "mbs_only sph" "fluid_only tdpf" "neither sph"; do
    ./reference "$csv" output scenes "scenes/${f% *}.yaml" "${f#* }"
done
# File names below the repository or the temporary folder.
sed "s|$PWD/||g; s|$root/||g" "$csv" > "$out/parser-fsi-yaml.csv"
