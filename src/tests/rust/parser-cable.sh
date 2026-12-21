#!/usr/bin/env bash
# Usage: bash parser-cable.sh BUILD OUT (Chrono_core with FEA)
# Each row: step, cable, local node (zero based), time, gravity Z,
# position, slope, velocity, slope velocity, then each support body's
# Z, vertical speed and angular velocity about Y.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-cable.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml="$root/src/chrono_thirdparty/yaml-cpp"
flags=(-std=c++17 -g0 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_PARSERS -I"$root/src" -I"$build" -I"$yaml/include" -isystem "$eigen")
cd "$tmp"
cat > reference.cpp <<'CPP'
#include "chrono_parsers/yaml/ChParserMbsYAML.h"
#include "chrono/fea/ChNodeFEAxyzD.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;

int main(int argc,char** argv) {
    if (argc != 3) return 1;
    parsers::ChParserMbsYAML parser(std::string(argv[1]), false);
    auto sys = parser.CreateSystem();
    parser.Populate(*sys);
    sys->SetNumThreads(1,1,1);
    if (sys->GetSolverType() != ChSolver::Type::MINRES ||
        sys->GetTimestepperType() != ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED ||
        sys->GetLinks().size()!=7 || sys->GetBodies().size()!=3)
        throw std::runtime_error("unexpected cable setup");
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
    for (int step=0;step<2;++step) {
        if(step) sys->DoStepDynamics(parser.GetTimestep());
        for(int b: {0,1}) {
            for (int i=0;i<(b?4:6);++i) {
                auto n=std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(
                    parser.FindNodeXYZ(b?"beam2":"beam1", i));
                if(!n) throw std::runtime_error("missing cable node");
                out<<step<<','<<b<<','<<i<<','<<sys->GetChTime()<<','<<sys->GetGravitationalAcceleration().z();
                for(auto p:{n->GetPos(),n->GetSlope1(),n->GetPosDt(),n->GetSlope1Dt()})
                    out<<','<<p.x()<<','<<p.y()<<','<<p.z();
                for(auto name:{"ground","mid_body","end_body"}){
                    auto body=parser.FindBodyByName(name);
                    out<<','<<body->GetPos().z()<<','<<body->GetPosDt().z()<<','<<body->GetAngVelParent().y();
                }
                out<<'\n';
            }
        }
    }
}
CPP
# Include the bundled YAML reader in the reference executable itself, so a
# shared core built without optional YAML or parser modules suffices.
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -I"$yaml/include" -I"$yaml/src" -c "$yaml"/src/*.cpp
"$compiler" "${flags[@]}" -c "$root/src/chrono/input_output/ChUtilsYAML.cpp"
printf '#include "chrono/ChConfig.h"\n#ifndef CHRONO_HAS_YAML\n#define CHRONO_HAS_YAML\n#endif\n' > yaml_settings.h
flags+=(-include "$PWD/yaml_settings.h")

"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserYAML.cpp" \
    "$root/src/chrono/input_output/ChOutput.cpp" "$root/src/chrono/assets/ChVisualSystem.cpp"
# Only the optional YAML reader is missing from the shared core. Compiling
# all of ChVisualShapeFEA.cpp twice would register its class factory twice.
awk '
    /^using namespace fea;/ { print; skip=1; next }
    /^#ifdef CHRONO_HAS_YAML/ { skip=0 }
    !skip
' "$root/src/chrono/assets/ChVisualShapeFEA.cpp" > visual_yaml.cpp
"$compiler" "${flags[@]}" -c visual_yaml.cpp
"$compiler" "${flags[@]}" -c "$root/src/chrono_parsers/yaml/ChParserMbsYAML.cpp" reference.cpp
"$compiler" *.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference
mkdir run
ln -s "$root/data" data
(cd run && "$tmp/reference" "$root/data/yaml/fea/mbs.yaml" "$out/parser-cable.csv")
awk -F, 'NF != 26 { exit 1 } END { if (NR != 20) exit 1 }' "$out/parser-cable.csv"
