#!/usr/bin/env bash
# bash parser-fsi-motors.sh BUILD OUT
# ChParserFsiYAML::CreateFsiSystem and DoStepDynamics on motor.yaml from
# rust/tests/parser-fsi-scenes.txt. Requires shared Chrono_core, Chrono_vehicle
# (for the image loader), yaml-cpp and Thrust headers. Runs SPH kernels on the host.
# Fields: motor kind (linear position, speed, force then rotation angle, speed,
# torque, then external force and torque for the controller replay), step, time,
# ball Z and Z speed, quaternion Z, angular speed Z and
# vertical SPH force on the ball. All quantities are in SI units.
# Cable fields: group (0 unchecked, 1 checked, 2 pair, 3 trio), step, node index in FSI registration order, solid and fluid counts, position, velocity, fluid force (XYZ in SI).
# Group 4 has two registered beams in a three-beam model. Group 5 is the
# free node of the unregistered beam, with its slope instead of fluid force.
# Compound fields: step, solid/particle counts, time, rotation (wxyz), position, linear
# velocity, angular velocity, force and torque (vectors in absolute axes, SI).
# Five steps for each of moving, fixed with both rates, linear only, spin only, and at rest.
# Then five steps with a full inertia tensor, and five with a full tensor and rotated COM on a centered sphere.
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
#include "chrono/fea/ChNodeFEAxyzD.h"
#include "chrono/utils/ChConstants.h"
#include "chrono_parsers/yaml/ChParserFsiYAML.h"
#include "chrono_fsi/sph/ChFsiFluidSystemSPH.h"

int main(int argc, char** argv) {
    std::cout.setstate(std::ios_base::failbit);
    if (std::string(argv[1]) == "compound") {
        using namespace chrono::fsi::sph;
        chrono::parsers::ChParserFsiYAML parser("./compound.yaml");
        parser.CreateFsiSystem();
        auto sph = std::dynamic_pointer_cast<ChFsiFluidSystemSPH>(parser.GetFluidSystem());
        auto fsi = parser.GetFsiSystem();
        auto body = parser.GetMbsParser().FindBodiesByName("ball").at(0);
        for (int step = 1; step <= 5; ++step) {
            fsi->DoStepDynamics(parser.GetTimestep());
            auto q = body->GetRot();
            std::printf("%d,%zu,%zu,%.17g,%.17g,%.17g,%.17g,%.17g", step,
                        sph->GetPositions(MarkerGroup::SOLID).size(), sph->GetPositions(MarkerGroup::FLUID).size(),
                        parser.GetMultibodySystem()->GetChTime(), q.e0(), q.e1(), q.e2(), q.e3());
            for (const auto& v : {body->GetPos(), body->GetPosDt(), body->GetAngVelParent(),
                                  fsi->GetFsiBodyForce(0), fsi->GetFsiBodyTorque(0)})
                std::printf(",%.17g,%.17g,%.17g", v.x(), v.y(), v.z());
            std::printf("\n");
        }
        return 0;
    }
    bool subset = std::string(argv[1]) == "subset";
    bool multi = subset || std::string(argv[1]) == "multi";
    if (multi || std::string(argv[1]) == "cable" || std::string(argv[1]) == "checked") {
        using namespace chrono::fsi::sph;
        bool check = std::string(argv[1]) == "checked";
        chrono::parsers::ChParserFsiYAML parser(multi ? "./multi_run.yaml" : check ? "./cable_checked.yaml" : "./cable.yaml");
        parser.CreateFsiSystem();
        auto sph = std::dynamic_pointer_cast<ChFsiFluidSystemSPH>(parser.GetFluidSystem());
        auto fsi = parser.GetFsiSystem();
        const auto& meshes = fsi->GetFsiInterface().GetMeshes1D();
        const int group = subset ? 4 : multi ? static_cast<int>(meshes.size()) : check;
        for (int step = 0; step <= 5; ++step) {
            if (step)
                fsi->DoStepDynamics(parser.GetTimestep());
            auto count = sph->GetPositions(MarkerGroup::SOLID).size();
            auto fluid = sph->GetPositions(MarkerGroup::FLUID).size();
            int index = 0;
            for (const auto& mesh : meshes) {
                for (unsigned int j = 0; j < mesh->GetNumNodes(); ++j) {
                    auto node = mesh->ind2ptr_map.at(j);
                    auto p = node->GetPos(), v = node->GetPosDt(), f = node->GetAccumulatedForce(mesh->fsi_accumulators[j]);
                    std::printf("%d,%d,%d,%zu,%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                                group, step, index++, count, fluid, p.x(), p.y(), p.z(), v.x(), v.y(), v.z(), f.x(), f.y(), f.z());
                }
            }
            if (subset) {
                auto node = std::dynamic_pointer_cast<chrono::fea::ChNodeFEAxyzD>(parser.GetMbsParser().FindNodeXYZ("cable", 0));
                if (!node || meshes.size() != 2)
                    return 1;
                auto p = node->GetPos(), v = node->GetPosDt(), d = node->GetSlope1();
                std::printf("5,%d,0,%zu,%zu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n",
                            step, count, fluid, p.x(), p.y(), p.z(), v.x(), v.y(), v.z(), d.x(), d.y(), d.z());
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

# Missing-only FEA declarations warn without changing the rigid run.
awk '/^simulation:/ {print "  fsi_meshes:\n    - name: missing"} {print}' compound.yaml > missing.yaml
mv compound.yaml original.yaml
mv missing.yaml compound.yaml
OMP_NUM_THREADS=1 ./actual compound > missing.csv 2> missing.log
grep -Fq "No FEA mesh with name 'missing' was found. Ignoring." missing.log
mv original.yaml compound.yaml
cp compound.yaml wrapper.yaml
cp mbs_model.yaml moving.yaml
for rates in moving both linear spin rest tensor rotated; do
    if [[ "$rates" == tensor || "$rates" == rotated ]]; then
        awk -v mode="$rates" '
            /^    - name: ball$/ && mode == "rotated" {print; print "      com:\n        orientation: [45, 0, 0]"; next}
            /products: / {$0 = "        products: [0.001, 0.002, -0.003]"}
            {print}
        ' moving.yaml > mbs_model.yaml
        if [[ "$rates" == rotated ]]; then cp centered.yaml compound.yaml; fi
    elif [[ "$rates" != moving ]]; then
        awk -v mode="$rates" '
            /^    - name: ball$/ {print; print "      fixed: true"; next}
            /initial_linear_velocity:/ && (mode == "spin" || mode == "rest") {next}
            /initial_angular_velocity:/ && (mode == "linear" || mode == "rest") {next}
            {print}
        ' moving.yaml > mbs_model.yaml
    fi
    OMP_NUM_THREADS=1 ./actual compound
done > "$out/parser-fsi-compound.csv"
mv moving.yaml mbs_model.yaml
head -n 5 "$out/parser-fsi-compound.csv" | cmp - missing.csv
# Only the outer frame applies. Repeat with conflicting child frames and
# compare each run with its frame-free children before keeping one copy.
cp mbs.yaml mbs.base
cp sph.yaml sph.base
frame() {
    awk -v axis="$2" -v value="$3" '{print}
        /^simulation:$/ {print "  frame_acceleration:\n    direction: [" axis "]\n    function:\n      type: CONSTANT\n      value: " value}
    ' "$1"
}
for outer in off on; do
    if [[ $outer == on ]]; then frame wrapper.yaml '1, 0, 0' 2 > compound.yaml
    else cp wrapper.yaml compound.yaml; fi
    cp mbs.base mbs.yaml
    sed 's/0, 0, -5/0, 0, -9/' sph.base > aligned.yaml
    cp aligned.yaml sph.yaml
    OMP_NUM_THREADS=1 ./actual compound > control.csv
    frame mbs.base '0, 1, 0' 4 > mbs.yaml
    frame aligned.yaml '0, 0, 1' 3 > sph.yaml
    OMP_NUM_THREADS=1 ./actual compound > nested.csv
    cmp control.csv nested.csv
    if [[ $outer == on ]]; then cat nested.csv >> "$out/parser-fsi-compound.csv"
    else head -n 5 "$out/parser-fsi-compound.csv" | cmp - nested.csv; fi
done
mv mbs.base mbs.yaml
mv sph.base sph.yaml
awk -F, 'NF != 23 || /nan|inf/ {exit 1} END {if (NR != 40) exit 1}' "$out/parser-fsi-compound.csv"
OMP_NUM_THREADS=1 ./actual mesh > "$out/parser-fsi-mesh.csv"
awk -F, 'NF != 4 || /nan|inf/ {exit 1} END {if (NR != 725) exit 1}' "$out/parser-fsi-mesh.csv"
# Cold cable solvers on the STAR case. Each block contains three nodes
# at initialization and five steps. The one-iteration samples must use
# the last finite iterate, even when its residual exceeds the tolerance.
cp cable.yaml krylov-wrapper.yaml
cp cable_mbs_solver.yaml krylov-solver.yaml
for step in 1e-4 5e-5; do
    sed "s/time_step: 1e-4/time_step: $step/" krylov-wrapper.yaml > cable.yaml
    for method in MINRES GMRES; do
        for iterations in 2000 1; do
            for precondition in true false; do
                sed -e "s/type: MINRES/type: $method/" \
                    -e "s/max_iterations: 2000/max_iterations: $iterations/" \
                    -e "s/enable_diagonal_preconditioner: true/enable_diagonal_preconditioner: $precondition/" \
                    krylov-solver.yaml > cable_mbs_solver.yaml
                OMP_NUM_THREADS=1 ./actual cable
            done
        done
    done
done > "$out/parser-fsi-cable-krylov.csv"
mv krylov-wrapper.yaml cable.yaml
mv krylov-solver.yaml cable_mbs_solver.yaml
awk -F, 'NF != 14 || /nan|inf/ {exit 1} END {if (NR != 288) exit 1}' "$out/parser-fsi-cable-krylov.csv"

# Cable rows are grouped by pattern (STAR then FULL), center removal, then embedded check.
cp cable.yaml cable.template
for pattern in STAR FULL; do
    # Preserve the original STAR replay. For FULL match the mechanical diameter to
    # the fluid width (3 particle spacings), as in flexible_cable_shaking_tank.
    if [[ $pattern == FULL ]]; then
        sed 's/diameter: 0.02/diameter: 0.15/' cable_mbs_model.yaml > full.yaml
        mv full.yaml cable_mbs_model.yaml
    fi
    for remove in false true; do
        sed "s/: STAR/: $pattern/;s/remove_center: false/remove_center: $remove/" cable.template > cable.yaml
        sed 's/check_embedded: false/check_embedded: true/' cable.yaml > cable_checked.yaml
        OMP_NUM_THREADS=1 ./actual cable
        OMP_NUM_THREADS=1 ./actual checked > checked.csv
        cat checked.csv
        if [[ $pattern == FULL && $remove == false ]]; then
            # Independently exercise the compiled parser's defaults without writing duplicate rows.
            sed '/bce_pattern_1D:/d; /remove_center:/d; /check_embedded:/d' cable.template > cable_checked.yaml
            OMP_NUM_THREADS=1 ./actual checked > defaults.csv
            cmp checked.csv defaults.csv
        fi
    done
done > "$out/parser-fsi-cable.csv"
# The last two FULL cases use the shaking tank acceleration to bend the cable.
for mode in NONE AVERAGE; do
    sed "s/node_directions: NONE/node_directions: $mode/" cable_shaking.yaml > cable_checked.yaml
    OMP_NUM_THREADS=1 ./actual checked
done >> "$out/parser-fsi-cable.csv"
# Register the longest cable last, reversing the pair or cycling the trio.
# The short and port cables prune fluid. The longest omits center markers.
for model in pair trio; do
    for mode in NONE AVERAGE; do
        sed "s/node_directions: NONE/node_directions: $mode/" "$model.yaml" > multi_run.yaml
        OMP_NUM_THREADS=1 ./actual multi
    done
done >> "$out/parser-fsi-cable.csv"
for mode in NONE AVERAGE; do
    sed "s/node_directions: NONE/node_directions: $mode/" subset.yaml > multi_run.yaml
    OMP_NUM_THREADS=1 ./actual subset > matched.csv
    cat matched.csv
    for where in first middle last; do
        awk -v where="$where" '
            /^    - name: short/ && where == "middle" {print "    - name: missing"}
            /^simulation:/ && where == "last" {print "    - name: missing"}
            {print}
            /^  fsi_meshes:/ && where == "first" {print "    - name: missing"}
        ' multi_run.yaml > missing.yaml
        mv multi_run.yaml valid.yaml
        mv missing.yaml multi_run.yaml
        OMP_NUM_THREADS=1 ./actual subset > skipped.csv 2> skipped.log
        grep -Fq "No FEA mesh with name 'missing' was found. Ignoring." skipped.log
        cmp matched.csv skipped.csv
        mv valid.yaml multi_run.yaml
    done
done >> "$out/parser-fsi-cable.csv"
awk -F, 'NF != 14 || /nan|inf/ {exit 1} END {if (NR != 384) exit 1}' "$out/parser-fsi-cable.csv"
