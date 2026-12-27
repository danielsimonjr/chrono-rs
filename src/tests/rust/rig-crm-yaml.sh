#!/usr/bin/env bash
# Usage: bash rig-crm-yaml.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Loads the wheel rig files with a CRM terrain of data/yaml/vehicle/wheel_rig and the scenes of
# rust/tests/rig-crm-scenes.txt with the real ChParserWheelRigYAML and ChParserSphYAML, compiled with CHRONO_CRM and
# CHRONO_VSG, and writes what LoadTerrainSPH leaves in the parser as rows of
#   file,path,value
# to OUT/rig-crm-yaml.csv, with the notes that it prints. A file that the parser rejects has one row "error" with the text of
# the exception, or `assertion`. The rows "without_crm" are the exceptions of the parser compiled without CHRONO_CRM. Numbers have 17 significant digits. Chrono::FSI needs CUDA, so the sources are compiled against the
# stand-in headers of fsi-standin.sh, and the terrain class is an empty stand-in: no rig and no fluid is created.
set -euo pipefail
build=$(realpath "${1:?Provide the build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/rig-crm-yaml.XXXXXXXX")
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
mkdir -p standin/chrono_vehicle/terrain
cat > standin/chrono_vehicle/terrain/CRMTerrain.h <<'CPP'
#pragma once
#include "chrono_fsi/sph/ChFsiProblemSPH.h"
#include "chrono_vehicle/ChTerrain.h"
namespace chrono {
namespace vehicle {
class CRMTerrain : public ChTerrain {
  public:
    std::shared_ptr<fsi::sph::ChFsiSystemSPH> GetFsiSystemSPH() { return nullptr; }
};
}  // namespace vehicle
}  // namespace chrono
CPP
cat > reference.cpp <<'CPP'
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>
#define private public
#define protected public
#include "chrono_parsers/yaml/ChParserWheelRigYAML.h"
#undef private
#undef protected
#include "chrono/core/ChDataPath.h"
#include "visual_rows.h"
using namespace chrono;
using namespace chrono::fsi::sph;
using namespace chrono::parsers;
namespace chrono {
namespace vehicle {
TERRAIN_PARAMS
// CreateRig is not called.
void ChWheelTestRig::SetTerrainCRM(const TerrainPatchSize&, const TerrainParamsCRM&) {}
void ChWheelTestRig::SetWheelActiveDomain() {}
void ChWheelTestRig::SetWheelActiveDomain(const ChAABB&) {}
}  // namespace vehicle
}  // namespace chrono

int main(int argc, char** argv) {
    // argv: output, then pairs: label file.
    SetChronoDataPath("");
    std::ofstream out(argv[1]);
    auto screen = std::cout.rdbuf();
    for (int a = 2; a + 1 < argc; a += 2) {
        Rows o;
        std::ostringstream text;
        std::cout.rdbuf(text.rdbuf());
        try {
            ChParserWheelRigYAML v(argv[a + 1]);
            using T = vehicle::ChWheelTestRig::TerrainType;
            const auto& c = v.m_params_crm;
            o.t("rig.terrain", v.m_terrain_type == T::CRM ? "CRM" : "?");
            o.n("rig.patch.length", v.m_patch_size.length);
            o.n("rig.patch.width", v.m_patch_size.width);
            o.n("rig.patch.depth", v.m_patch_size.depth);
            dump(o, "rig.crm.sph", c.sph_params);
            dump(o, "rig.crm.soil", c.mat_props);
            o.n("rig.crm.step", c.step_cfd);
            o.n("rig.crm.sides", c.sides);
            o.f("rig.crm.depth_based_pressure", c.depth_based_pressure);
            dump(o, "rig.crm.sph_visual", v.m_vis_sph_settings);
            std::istringstream lines(text.str());
            int n = 0;
            for (std::string line; std::getline(lines, line);)
                if (line.rfind("Note: ", 0) == 0)
                    o.t("rig.crm.note." + std::to_string(n++), line.substr(6));
        } catch (const std::exception& e) {
            o.r.clear();
            // An assertion names a source line.
            std::string what = e.what();
            o.t("error", what.rfind("Expression ", 0) == 0 ? "assertion" : what);
        }
        std::cout.rdbuf(screen);
        for (auto& kv : o.r)
            out << argv[a] << ',' << kv.first << ',' << kv.second << '\n';
    }
    return 0;
}
CPP
rig="$root/src/chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.cpp"
sed -n '/^ChWheelTestRig::TerrainParamsCRM::TerrainParamsCRM()/,/^}/p' "$rig" > params.txt
test "$(wc -l < params.txt)" -gt 10
sed -i -e '/^TERRAIN_PARAMS$/{r params.txt' -e 'd}' reference.cpp

# ChConfig.h and ChConfigVehicle.h undefine the macros of the modules that the build does not have.
cat > settings.h <<'CPP'
#include "chrono/ChConfig.h"
#include "chrono_vehicle/ChConfigVehicle.h"
#ifndef CHRONO_HAS_YAML
#define CHRONO_HAS_YAML
#endif
#define CHRONO_VSG
#define CHRONO_CRM
CPP
cat > plain.cpp <<'CPP'
// A parser built without CHRONO_CRM: the text of the exception for each file.
#include <fstream>
#include "chrono/core/ChDataPath.h"
#include "chrono_parsers/yaml/ChParserWheelRigYAML.h"
#ifdef CHRONO_CRM
#error "this build has no CRM terrain"
#endif
int main(int argc, char** argv) {
    chrono::SetChronoDataPath("");
    std::ofstream out(argv[1], std::ios::app);
    for (int a = 2; a < argc; a++) {
        std::string what = "none";
        try {
            chrono::parsers::ChParserWheelRigYAML v(argv[a]);
        } catch (const std::exception& e) {
            what = e.what();
        }
        out << argv[a] << ",without_crm," << what << '\n';
    }
    return 0;
}
CPP
grep -v 'define CHRONO_VSG\|define CHRONO_CRM' settings.h > plain_settings.h
flags=(-std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$tmp/standin" -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen" -include "$tmp/settings.h")
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -DYAML_CPP_STATIC_DEFINE -w -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
parsers="$root/src/chrono_parsers/yaml"
mkdir plain
plain=("${flags[@]}")
plain[${#plain[@]}-1]="$tmp/plain_settings.h"
(cd plain && "$compiler" "${plain[@]}" -c "$parsers/ChParserYAML.cpp" "$parsers/ChParserMbsYAML.cpp" "$parsers/ChParserWheelRigYAML.cpp" ../plain.cpp) &
"$compiler" "${flags[@]}" -c "$parsers/ChParserYAML.cpp" "$parsers/ChParserMbsYAML.cpp" "$parsers/ChParserCfdYAML.cpp" "$parsers/ChParserSphYAML.cpp" \
    "$parsers/ChParserWheelRigYAML.cpp" sph_standin.cpp sph_visual_standin.cpp reference.cpp
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o reference
wait $!
ls *.o | grep -v "^ChParser\|standin\|^reference" | xargs "$compiler" plain/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o plain_reference

mkdir run
cd run
ln -s "$root/data" data
mkdir scenes
awk '/^=== /{ file = "scenes/" $2; next } { print > file }' "$root/rust/tests/rig-crm-scenes.txt"
args=()
for f in data/yaml/vehicle/wheel_rig/{wheel_rig_crm,viper_wheel_rig_crm,wheel_suspension_rig_crm}.yaml scenes/rig_*.yaml; do args+=("$f" "$f"); done
"$tmp/reference" "$out/rig-crm-yaml.csv" "${args[@]}"
"$tmp/plain_reference" "$out/rig-crm-yaml.csv" data/yaml/vehicle/wheel_rig/{wheel_rig_crm,viper_wheel_rig_crm,wheel_suspension_rig_crm}.yaml scenes/rig_{fluid,named_crm}.yaml
test -s "$out/rig-crm-yaml.csv"
