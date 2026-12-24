#!/usr/bin/env bash
# Usage: bash parser-cable.sh BUILD OUT (Chrono_core with FEA)
# Each row: step, cable, local node (zero based), time, gravity Z,
# position, slope, velocity, slope velocity, then each support body's
# Z, vertical speed and angular velocity about Y.
# Also emits parser-cable-motion.csv. At selected steps, each row holds
# step, time, end nodal force X/Z, ten nodes (x,z per position, slope,
# velocity and slope rate), three supports (x,z,qw,qy,vx,vz,omega_y),
# and four node reactions (local fx,fz and slope torque_y on the node).
# parser-cable-spatial.csv uses a non-collinear variant, XYZ instead of
# XZ throughout, complete WXYZ body quaternions and world angular velocities.
set -euo pipefail
spatial=$(realpath "$(dirname "$0")/../../../rust/tests/parser-cable-spatial.yaml")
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
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;

int main(int argc,char** argv) {
    if (argc != 4 && argc != 3) return 1;
    const bool spatial = argc == 3;
    parsers::ChParserMbsYAML parser(std::string(argv[1]), false);
    auto sys = parser.CreateSystem();
    parser.Populate(*sys);
    sys->SetNumThreads(1,1,1);
    if (sys->GetSolverType() != ChSolver::Type::MINRES ||
        sys->GetTimestepperType() != ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED ||
        sys->GetLinks().size()!=7 || sys->GetBodies().size()!=3)
        throw std::runtime_error("unexpected cable setup");
    std::ofstream out;
    if (!spatial) out.open(argv[2]);
    out << std::setprecision(17);
    std::ofstream motion(argv[argc-1]);
    motion << std::setprecision(17);
    auto find = [&](int i) {
        return std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(
            parser.FindNodeXYZ(i<6?"beam1":"beam2", i<6?i:i-6));
    };
    auto vector = [&](const ChVector3d& v) {
        motion << ',' << v.x();
        if (spatial) motion << ',' << v.y();
        motion << ',' << v.z();
    };
    const int start=spatial ? 33 : 65;
    for (int step=0;step<=(spatial ? 96 : 128);++step) {
        auto load = (step>=start && step<start+32) ? ChVector3d(.5,spatial ? -1.5 : 0.,2) : VNULL;
        if (step) find(9)->SetForce(load);
        if(step) sys->DoStepDynamics(parser.GetTimestep());
        if (step==1 || step==start || step==start+32 || step%8==0) {
            motion << step << ',' << sys->GetChTime();
            vector(load);
            for (int i=0;i<10;++i) {
                auto n=find(i);
                vector(n->GetPos()); vector(n->GetSlope1()); vector(n->GetPosDt()); vector(n->GetSlope1Dt());
            }
            for(auto name:{"ground","mid_body","end_body"}) {
                auto b=parser.FindBodyByName(name);
                vector(b->GetPos());
                auto q=b->GetRot();
                motion<<','<<q.e0();
                if(spatial) motion<<','<<q.e1();
                motion<<','<<q.e2();
                if(spatial) motion<<','<<q.e3();
                vector(b->GetPosDt());
                if(spatial) vector(b->GetAngVelParent());
                else motion<<','<<b->GetAngVelParent().y();
            }
            for (int i:{0,5,6,9}) {
                ChVector3d force,torque;
                for (const auto& link : sys->GetLinks()) {
                    auto p=std::dynamic_pointer_cast<fea::ChLinkNodeFrame>(link);
                    auto d=std::dynamic_pointer_cast<fea::ChLinkNodeSlopeFrame>(link);
                    if(p && p->GetConstrainedNode()==find(i)) force=p->GetReactionOnNode();
                    if(d && d->GetConstrainedNode()==find(i)) torque=d->GetReactionOnNode();
                }
                vector(force);
                if(spatial) vector(torque);
                else motion<<','<<torque.y();
            }
            motion<<'\n';
        }
        if (spatial || step>1) continue;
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
(cd run && "$tmp/reference" "$root/data/yaml/fea/mbs.yaml" "$out/parser-cable.csv" "$out/parser-cable-motion.csv")
awk -F, 'NF != 26 { exit 1 } END { if (NR != 20) exit 1 }' "$out/parser-cable.csv"
awk -F, 'NF!=117 || /nan|inf/ {exit 1} END {if (NR!=20) exit 1}' "$out/parser-cable-motion.csv"

cp "$spatial" run/model_cables.yaml
# The rotated 3D stiffness blocks require more MINRES iterations than
# the planar example for the direct and iterative solutions to agree.
sed -e 's/max_iterations: 200/max_iterations: 2000/' -e 's/tolerance: 1e-10/tolerance: 1e-13/' \
    "$root/data/yaml/fea/solver.yaml" > run/solver.yaml
sed '/end_time: 100/a\  gravity: [0.125, -0.25, -9.8]' "$root/data/yaml/fea/mbs.yaml" > run/mbs.yaml
(cd run && "$tmp/reference" "$tmp/run/mbs.yaml" "$out/parser-cable-spatial.csv")
awk -F, 'NF!=188 || /nan|inf/ {exit 1} END {if (NR!=16) exit 1}' "$out/parser-cable-spatial.csv"
