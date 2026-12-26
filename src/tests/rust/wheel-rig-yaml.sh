#!/usr/bin/env bash
# Usage: bash wheel-rig-yaml.sh BUILD OUT (shared Chrono_core, Chrono_vehicle, Chrono_postprocess and Chrono_parsers with
# YAML; no CRM terrain)
# Create and step the test rig of the real ChParserWheelRigYAML. The YAML files are the sections of
# rust/tests/wheel-rig-yaml-scenes.txt; a data file has a name relative to data/. The solver is SPARSE_QR and the multibody step 1 ms.
# The drop speed is 0.47 m/s: at 0.5 m/s the 10 mm above the terrain are exactly 20 steps, and rounding alone (depth 0 or
# 5e-14 m) then decides whether the drop phase ends one step of the rig earlier.
# Cases (N.yaml):
#   0 HMMWV wheel and TMeasy tire with FOUR_POINTS, NSC, camber, slip angle in degrees, ASCII SERIES output, PNG plots of
#     the measuring frames with unknown channels and a range
#   1 HMMWV front suspension, SMC, normal load of the test, steering angle in degrees with feedback, PDF plots without output database
#   2 coarse mesh tire, SCM terrain, constant slip, rig step of the solver, ASCII FRAMES output, no plots
#   3 custom assembly of the registered factory (generic multi-link), steering actuator, angles in rad, plots in windows
#   4 SUSPEND without measurements: no frames to plot
#   5 no factory for the custom assembly   6 TMeasy tire on SCM   7 TMeasy tire on granular terrain   8 as 5, but a
#   factory of that name is registered twice: the last one counts
# Headerless wheel-rig-yaml.csv, padded with zeros to 26 numbers, the kind first:
#   0, case, OutputEnabled, PlotsEnabled, whether GetRig is null before CreateRig, whether it is the created rig after it,
#      rig step, normal load, whether WriteOutput before CreateRig left the database null
#   1, case, step, time, the 21 or 22 output channels
#   2, case, code of the exception of CreateRig (1 Unregistered custom wheel assembly, 2 Incompatible tire and terrain)
# wheel-rig-yaml.txt: "=== name" and the text of each output file and Gnuplot script, "=== warnings N" and the
# text of GeneratePlots on cerr.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-rig-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/rig.cpp" <<'CPP'
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include "chrono_parsers/yaml/ChParserWheelRigYAML.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
using namespace chrono;
using namespace chrono::vehicle;
using chrono::parsers::ChParserWheelRigYAML;

static std::FILE* numbers;
static std::ofstream texts;

static void row(std::vector<double> v) {
    v.resize(26, 0.0);
    for (size_t i = 0; i < v.size(); i++)
        std::fprintf(numbers, i ? ",%.17g" : "%.17g", v[i]);
    std::fprintf(numbers, "\n");
}

static std::shared_ptr<ChWheelTestRig::WheelAssembly> json_files(ChSystem& sys, const YAML::Node& a) {
    auto file = [&](const char* key) { return GetVehicleDataFile(a[key].as<std::string>()); };
    // The class of these assemblies is local to ChWheelTestRig.cpp: a rig of the same system makes one.
    ChWheelTestRig rig(sys, ReadWheelJSON(file("wheel")), ReadTireJSON(file("tire")), ReadSuspensionJSON(file("suspension")));
    return rig.m_wheel_assembly;
}

static void run(const std::string& scenes, const std::string& dir, int scene, int number, int steps, int every) {
    ChParserWheelRigYAML parser(scenes + "/" + std::to_string(scene) + ".yaml", false);
    parser.SetOutputDir(dir);
    auto sys = parser.CreateSystem();
    parser.WriteOutput(0, 0);
    bool empty = !parser.m_output_db;
    bool null = !parser.GetRig();
    if (number == 8)
        parser.RegisterWheelAssembly("nobody", [](ChSystem&, const YAML::Node&) { return std::shared_ptr<ChWheelTestRig::WheelAssembly>(); });
    if (number == 8)
        parser.RegisterWheelAssembly("nobody", [](ChSystem& s, const YAML::Node&) {
            ChWheelTestRig other(s, ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json")),
                                 ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json")));
            return other.m_wheel_assembly;
        });
    if (number != 5)
        parser.RegisterWheelAssembly("json_files", json_files);
    std::shared_ptr<ChWheelTestRig> rig;
    try {
        rig = parser.CreateRig(*sys);
    } catch (const std::exception& e) {
        std::string what = e.what();
        row({2, double(number), what == "Unregistered custom wheel assembly" ? 1. : what == "Incompatible tire and terrain" ? 2. : -1.});
        return;
    }
    double step = parser.GetRigStep();
    row({0, double(number), double(parser.OutputEnabled()), double(parser.PlotsEnabled()), double(null), double(parser.GetRig() == rig), step,
         rig->GetNormalLoad(), double(empty)});
    int frame = 0;
    for (int i = 0; i <= steps; i++) {
        if (i % every == 0) {
            parser.WriteOutput(frame++, sys->GetChTime());
            std::vector<double> v = {1, double(number), double(i), sys->GetChTime()};
            for (const auto& c : rig->GetOutputChannels())
                v.push_back(c.value);
            row(v);
        }
        rig->Advance(step);
    }
    std::ostringstream warnings;
    auto* old = std::cerr.rdbuf(warnings.rdbuf());
    parser.GeneratePlots();
    std::cerr.rdbuf(old);
    texts << "=== warnings " << number << "\n" << warnings.str();
}

int main(int argc, char** argv) {
    std::string scenes = argv[1], out = argv[2];
    SetVehicleDataPath("vehicle/");
    numbers = std::fopen((out + "/wheel-rig-yaml.csv").c_str(), "w");
    texts.open(out + "/wheel-rig-yaml.txt");
    std::cout.setstate(std::ios_base::failbit);
    const int steps[] = {60, 60, 60, 60, 10, 1, 1, 1, 10}, every[] = {4, 4, 6, 4, 5, 1, 1, 1, 5};
    for (int number = 0; number < 9; number++) {
        std::string dir = scenes + "/out";
        std::filesystem::remove_all(dir);
        std::filesystem::create_directory(dir);
        run(scenes, dir, number == 8 ? 5 : number, number, steps[number], every[number]);
        std::map<std::string, std::string> files;
        for (const auto& f : std::filesystem::directory_iterator(dir)) {
            std::ifstream in(f.path());
            std::stringstream s;
            s << in.rdbuf();
            files[f.path().filename().string()] = s.str();
        }
        for (auto& [name, text] : files) {
            for (size_t at; (at = text.find(dir)) != std::string::npos;)
                text.replace(at, dir.size(), "OUT");
            texts << "=== " << number << "/" << name << "\n" << text;
            if (!text.empty() && text.back() != '\n')
                texts << "\n";
        }
    }
    std::fclose(numbers);
    return 0;
}
CPP
mkdir "$tmp/bin" "$tmp/scenes"
# The parser is compiled here as with an installed Gnuplot; the plots only need the script: a gnuplot that does nothing.
printf '#!/bin/sh\nexit 0\n' > "$tmp/bin/gnuplot"
chmod +x "$tmp/bin/gnuplot"
awk -v dir="$tmp/scenes" '/^=== /{file = dir "/" $2; next} {print > file}' "$root/rust/tests/wheel-rig-yaml-scenes.txt"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/ChConfigVehicle.h"
mkdir -p "$tmp/chrono_vehicle" && mv "$tmp/ChConfigVehicle.h" "$tmp/chrono_vehicle/"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCHRONO_HAS_YAML -DCHRONO_HAS_GNUPLOT -DCH_API_COMPILE_PARSERS -fno-access-control -w \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$tmp" \
    -isystem "$eigen" "$tmp/rig.cpp" "$root/src/chrono_parsers/yaml/ChParserWheelRigYAML.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_parsers -lChrono_vehicle -lChrono_postprocess \
    -lChrono_core -lyaml-cpp -o "$tmp/rig"
cd "$root/data"
PATH="$tmp/bin:$PATH" "$tmp/rig" "$tmp/scenes" "$out"
