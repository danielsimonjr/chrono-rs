#!/usr/bin/env bash
# bash parser-fsi-motors.sh BUILD OUT
# ChParserFsiYAML::CreateFsiSystem and DoStepDynamics on motor.yaml from
# rust/tests/parser-fsi-scenes.txt. Requires shared Chrono_core, Chrono_vehicle
# (for the image loader), yaml-cpp and Thrust headers. Runs SPH kernels on the host.
# Fields: motor kind (linear position, speed, force then rotation angle, speed,
# torque), step, time, ball Z and Z speed, quaternion Z, angular speed Z and
# vertical SPH force on the ball. All quantities are in SI units.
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
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include "chrono_parsers/yaml/ChParserFsiYAML.h"

int main(int, char** argv) {
    std::cout.setstate(std::ios_base::failbit);
    chrono::parsers::ChParserFsiYAML parser("./motor.yaml");
    parser.CreateFsiSystem();
    auto fsi = parser.GetFsiSystem();
    auto ball = parser.GetMbsParser().FindBodiesByName("ball").at(0);
    for (int i = 1; i <= 3; ++i) {
        fsi->DoStepDynamics(parser.GetTimestep());
        std::printf("%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", std::atoi(argv[1]), i,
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
cp motor_model.yaml base.yaml
types=(LINEAR ROTATION)
modes=(POSITION SPEED FORCE)
amplitudes=(0.0001 0.08 30 0.001 1.5 0.2)
for k in {0..5}; do
    sed -e "s/LINEAR/${types[k/3]}/" -e "s/POSITION/${modes[k%3]}/" -e "s/0\.0001/${amplitudes[k]}/" base.yaml >motor_model.yaml
    OMP_NUM_THREADS=1 ./actual "$k"
done | grep -E '^[0-5],' > "$out/parser-fsi-motors.csv"
test "$(wc -l < "$out/parser-fsi-motors.csv")" = 18
