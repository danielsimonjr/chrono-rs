#!/usr/bin/env bash
# Usage: bash vehicle-steering-limits.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# WheeledVehicle::GetMinTurningRadius and GetMaxSteeringAngle of the JSON HMMWV (HMMWV_Vehicle_4WD.json), read in
# the constructor, for five variants of the vehicle file:
#   0 as shipped (7.62 m, 30.23 deg); 1 without "Minimum Turning Radius" (default 20 m);
#   2 without "Maximum Steering Angle (deg)" (estimate asin(wheelbase / (radius - track / 2)));
#   3 without either key; 4 without the angle and with a radius of 2 m, where the estimate has no arcsine;
#   5 a radius of 0 and 6 a radius of -7.62 m, 7 an angle of 0 and 8 an angle of -30.23 deg, which Create keeps;
#   9 the three-axle generic/vehicle/Vehicle_ThreeAxles.json as shipped (no radius, 25 deg) and 10 without its angle;
#   11 the walking-beam mtv/vehicle/MTV_Vehicle_WalkingBeam.json as shipped (11 m, 0.43 deg) and 12 without its angle.
# OUT/limits.csv, headerless, 17 significant digits: variant, GetMinTurningRadius (m), GetMaxSteeringAngle (rad),
# GetWheelbase (m), GetWheeltrack(0) (m). A NaN angle is printed as nan.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-steering-limits.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
source="$repo/data/vehicle/hmmwv/vehicle/HMMWV_Vehicle_4WD.json"
radius='"Minimum Turning Radius": 7.62,'
angle='"Maximum Steering Angle (deg)": 30.23,'
for key in "$radius" "$angle"; do
    [ "$(grep -cF "$key" "$source")" = 1 ] || { echo "missing $key" >&2; exit 1; }
done
cp "$source" "$tmp/v0.json"
grep -vF "$radius" "$source" > "$tmp/v1.json"
grep -vF "$angle" "$source" > "$tmp/v2.json"
grep -vF "$radius" "$source" | grep -vF "$angle" > "$tmp/v3.json"
grep -vF "$angle" "$source" | sed 's/"Minimum Turning Radius": 7.62,/"Minimum Turning Radius": 2,/' > "$tmp/v4.json"
grep -qF '"Minimum Turning Radius": 2,' "$tmp/v4.json"
edit() { sed "s/$1/$2/" "$source" > "$tmp/v$3.json"; grep -qF "$2" "$tmp/v$3.json"; }
edit '"Minimum Turning Radius": 7.62,' '"Minimum Turning Radius": 0,' 5
edit '"Minimum Turning Radius": 7.62,' '"Minimum Turning Radius": -7.62,' 6
edit '"Maximum Steering Angle (deg)": 30.23,' '"Maximum Steering Angle (deg)": 0,' 7
edit '"Maximum Steering Angle (deg)": 30.23,' '"Maximum Steering Angle (deg)": -30.23,' 8
three="$repo/data/vehicle/generic/vehicle/Vehicle_ThreeAxles.json"
walking="$repo/data/vehicle/mtv/vehicle/MTV_Vehicle_WalkingBeam.json"
cp "$three" "$tmp/v9.json"
sed '/"Maximum Steering Angle (deg)"/d' "$three" > "$tmp/v10.json"
cp "$walking" "$tmp/v11.json"
sed '/"Maximum Steering Angle (deg)"/d' "$walking" > "$tmp/v12.json"
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static void number(double x) {
    if (std::isnan(x))
        std::printf(",nan");
    else
        std::printf(",%.17g", x);
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    for (int variant = 0; variant < 13; variant++) {
        WheeledVehicle vehicle(std::string(argv[2]) + "/v" + std::to_string(variant) + ".json", ChContactMethod::NSC);
        std::printf("%d", variant);
        number(vehicle.GetMinTurningRadius());
        number(vehicle.GetMaxSteeringAngle());
        number(vehicle.GetWheelbase());
        number(vehicle.GetWheeltrack(0));
        std::printf("\n");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/limits"
"$tmp/limits" "$repo" "$tmp" | grep -v '^Loaded' > "$out/limits.csv"
