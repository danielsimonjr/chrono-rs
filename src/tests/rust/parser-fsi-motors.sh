#!/usr/bin/env bash
# bash parser-fsi-motors.sh BUILD OUT
# ChParserFsiYAML::CreateFsiSystem and DoStepDynamics on motor.yaml from
# rust/tests/parser-fsi-scenes.txt. Requires shared Chrono_core, Chrono_vehicle
# (for the image loader), yaml-cpp and Thrust headers. Runs SPH kernels on the host.
# Fields: motor kind (linear position, speed, force then rotation angle, speed,
# torque, then external force and torque for the controller replay), step, time,
# ball Z and Z speed, quaternion Z, angular speed Z and
# vertical SPH force on the ball. All quantities are in SI units.
# Cable fields: step, node index, solid marker count, position, velocity, fluid force (XYZ in SI).
# Mesh fixture fields are group (0 fluid, 1 solid), X, Y and Z after pruning.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=${CXX:-$(setting CMAKE_CXX_COMPILER)}
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/parser-fsi-motors.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include "chrono_fsi/ChFsiInterface.h"
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/utils/ChConstants.h"
#include "chrono_parsers/yaml/ChParserFsiYAML.h"
#include "chrono_fsi/sph/ChFsiFluidSystemSPH.h"

int main(int argc, char** argv) {
    std::cout.setstate(std::ios_base::failbit);
    if (std::string(argv[1]) == "cable") {
        using namespace chrono::fsi::sph;
        chrono::parsers::ChParserFsiYAML parser("./cable.yaml");
        parser.CreateFsiSystem();
        auto sph = std::dynamic_pointer_cast<ChFsiFluidSystemSPH>(parser.GetFluidSystem());
        auto fsi = parser.GetFsiSystem();
        auto mesh = fsi->GetFsiInterface().GetMeshes1D().at(0);
        for (int step = 0; step <= 5; ++step) {
            if (step)
                fsi->DoStepDynamics(parser.GetTimestep());
            auto count = sph->GetPositions(MarkerGroup::SOLID).size();
            for (int j = 0; j < 3; ++j) {
                auto node = mesh->ind2ptr_map.at(j);
                auto p = node->GetPos(), v = node->GetPosDt(), f = node->GetAccumulatedForce(mesh->fsi_accumulators[j]);
                std::printf("%d,%d,%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", step, j, count,
                            p.x(), p.y(), p.z(), v.x(), v.y(), v.z(), f.x(), f.y(), f.z());
            }
        }
        return 0;
    }
    if (std::string(argv[1]) == "mesh") {
        using namespace chrono::fsi::sph;
        chrono::parsers::ChParserFsiYAML parser("./mesh.yaml");
        parser.CreateFsiSystem();
        auto sph = std::dynamic_pointer_cast<ChFsiFluidSystemSPH>(parser.GetFluidSystem());
        for (auto group : {MarkerGroup::FLUID, MarkerGroup::SOLID})
            for (auto p : sph->GetPositions(group))
                std::printf("%d,%.17g,%.17g,%.17g\n", int(group == MarkerGroup::SOLID), p.x, p.y, p.z);
        return 0;
    }
    chrono::parsers::ChParserFsiYAML parser("./motor.yaml");
    parser.CreateFsiSystem();
    auto fsi = parser.GetFsiSystem();
    if (std::string(argv[1]) == "gravity") {
        auto sph = std::dynamic_pointer_cast<chrono::fsi::sph::ChFsiFluidSystemSPH>(parser.GetFluidSystem());
        const double base = std::atof(argv[2]);
        const double amplitude = std::atof(argv[3]);
        for (int i = 0; i <= 2; ++i) {
            const double t = i ? (i - 1) * parser.GetTimestep() : 0;
            if (i)
                fsi->DoStepDynamics(parser.GetTimestep());
            chrono::ChVector3d expected(i ? -amplitude * std::cos(chrono::CH_PI * t) : 0, 0, base);
            for (auto g : {parser.GetMultibodySystem()->GetGravitationalAcceleration(),
                           sph->GetGravitationalAcceleration()}) {
                if (!((g - expected).Length() < 1e-13)) {
                    std::cerr << "Step " << i << " gravity " << g << " expected " << expected << std::endl;
                    return 1;
                }
            }
        }
        return 0;
    }
    auto ball = parser.GetMbsParser().FindBodiesByName("ball").at(0);
    const int kind = std::atoi(argv[1]);
    const bool controlled = argc > 2;
    const double amplitude = controlled ? std::atof(argv[2]) : 0;
    for (int i = 1; i <= (controlled ? 5 : 3); ++i) {
        // Leave the fourth command untouched to exercise held values and rates.
        if (controlled && i != 4) {
            const double value = i == 2 ? amplitude : i == 3 ? -0.5 * amplitude : 0;
            if (kind < 6)
                parser.GetMbsParser().ApplyMotorControllerActuations({{"drive", value}});
            else
                parser.GetMbsParser().ApplyLoadControllerLoads({{"push", {0, 0, value}}});
        }
        fsi->DoStepDynamics(parser.GetTimestep());
        std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", kind, i,
                    parser.GetMultibodySystem()->GetChTime(), ball->GetPos().z(), ball->GetPosDt().z(),
                    ball->GetRot().e3(), ball->GetAngVelParent().z(), fsi->GetFsiBodyForce(0).z());
    }
}
CPP
# Restrict the host shim to one compiler at a time.
sed 's/xargs -P "$(nproc)"/xargs -P 1/' "$root/src/tests/rust/sph-host-library.sh" > "$tmp/host.sh"
source "$tmp/host.sh"
sph_host_library "$tmp/sph"
cat > "$tmp/fsi-settings.h" <<'CPP'
#include "chrono/ChConfig.h"
#ifndef CHRONO_HAS_YAML
#define CHRONO_HAS_YAML
#endif
#define CHRONO_FSI
#define CHRONO_FSI_SPH
#undef CHRONO_FSI_TDPF
#undef CHRONO_VSG
CPP
cd "$tmp"
flags=(-O0 -g0 -w "${sph_host_flags[@]}" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty"
       -DCH_API_COMPILE_PARSERS -DEIGEN_DONT_PARALLELIZE -include "$tmp/fsi-settings.h")
for file in "$root"/src/chrono_parsers/yaml/ChParser{,Mbs,Cfd,Sph,Fsi}YAML.cpp main.cpp; do
    "$compiler" "${flags[@]}" -c "$file" -o "$(basename "$file").o"
done
"$compiler" ./*.cpp.o "$tmp/sph/libsphhost.a" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lyaml-cpp -lChrono_vehicle -lChrono_core -lpthread -o actual
awk '/^=== /{file=$2;next} {print >file}' "$root/rust/tests/parser-fsi-scenes.txt"
# A frame update must use the wrapper gravity, even if the SPH file has a different value.
cp motor.yaml motor.saved
cp sph_quiet.yaml sph.saved
for pair in "-9.81 -5" "-3 -7" "-3 -3"; do
    read -r wrapper nested <<< "$pair"
    sed "s/0, 0, -5/0, 0, $nested/" sph.saved >sph_quiet.yaml
    for amplitude in "" 0 2; do
        cp neither.yaml motor.yaml
        echo "  gravity: [0, 0, $wrapper]" >>motor.yaml
        if [[ -n $amplitude ]]; then
            cat >>motor.yaml <<FRAME
  frame_acceleration:
    direction: [1, 0, 0]
    function:
      type: SINE
      amplitude: $amplitude
      frequency: 0.5
      phase: 90
FRAME
        fi
        OMP_NUM_THREADS=1 ./actual gravity "$wrapper" "${amplitude:-0}"
    done
done
mv motor.saved motor.yaml
mv sph.saved sph_quiet.yaml
cp motor_model.yaml base.yaml
types=(LINEAR ROTATION)
modes=(POSITION SPEED FORCE)
amplitudes=(0.0001 0.08 30 0.001 1.5 0.2)
for k in {0..5}; do
    sed -e "s/LINEAR/${types[k/3]}/" -e "s/POSITION/${modes[k%3]}/" -e "s/0\.0001/${amplitudes[k]}/" base.yaml >motor_model.yaml
    OMP_NUM_THREADS=1 ./actual "$k"
done | grep -E '^[0-5],' > "$out/parser-fsi-motors.csv"
test "$(wc -l < "$out/parser-fsi-motors.csv")" = 18

# Controller commands are applied to the installed multibody instance before
# each outer step. The two free-body cases use a force and a torque.
amplitudes+=(30 0.2)
for k in {0..7}; do
    if (( k < 6 )); then
        sed -e "s/LINEAR/${types[k/3]}/" -e "s/POSITION/${modes[k%3]}/" -e 's/SINE/CONTROLLER/' base.yaml > motor_model.yaml
    else
        sed '/^  motors:/,$d' base.yaml > motor_model.yaml
        printf '  load_controllers:\n    - name: push\n' >> motor_model.yaml
        if (( k == 6 )); then
            printf '      type: FORCE\n      body: ball\n      local_load: false\n      point: [0, 0, 0]\n      local_point: true\n' >> motor_model.yaml
        else
            printf '      type: TORQUE\n      body: ball\n      local_load: true\n' >> motor_model.yaml
        fi
    fi
    OMP_NUM_THREADS=1 ./actual "$k" "${amplitudes[k]}"
done | grep -E '^[0-7],' > "$out/parser-fsi-commands.csv"
awk -F, 'NF != 8 || /nan|inf/ {exit 1} END {if (NR != 40) exit 1}' "$out/parser-fsi-commands.csv"

OMP_NUM_THREADS=1 ./actual mesh > "$out/parser-fsi-mesh.csv"
awk -F, 'NF != 4 || /nan|inf/ {exit 1} END {if (NR != 725) exit 1}' "$out/parser-fsi-mesh.csv"
OMP_NUM_THREADS=1 ./actual cable > "$out/parser-fsi-cable.csv"
awk -F, 'NF != 12 || /nan|inf/ {exit 1} END {if (NR != 18) exit 1}' "$out/parser-fsi-cable.csv"
