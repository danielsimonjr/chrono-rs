#!/usr/bin/env bash
# bash hmmwv-motion.sh BUILD OUT. Run both complete wrappers with two chassis spheres.
# Variant bits: SMC (1), initial 1 mm overlap with each fixed sphere (2), Reduced (4).
# CSV: variant, 0.1 ms step, contacts, chassis reference position, quaternion and speed (SI).
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/hmmwv-motion.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include "chrono/utils/ChBodyGeometry.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class Model>
static void run(int variant) {
    const bool smc = variant & 1;
    const bool hit = variant & 2;
    const auto method = smc ? ChContactMethod::SMC : ChContactMethod::NSC;
    Model model;
    model.SetContactMethod(method);
    model.SetTireType(TireModelType::TMEASY);
    model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
    utils::ChBodyGeometry geometry;
    geometry.materials.resize(2);
    geometry.materials[0].mu = 0.125f;
    geometry.materials[0].cr = 0.25f;
    geometry.materials[0].Y = 1e7f;
    geometry.materials[1].mu = 0.5f;
    geometry.materials[1].cr = 0.125f;
    geometry.coll_spheres.emplace_back(ChVector3d(-0.5, 0, 0), 0.4, 1);
    geometry.coll_spheres.emplace_back(ChVector3d(0.5, 0, 0), 0.4, 0);
    model.SetChassisCollisionGeometry(geometry);
    model.Initialize();
    auto sys = model.GetSystem();
    auto& vehicle = model.GetVehicle();
    RigidTerrain terrain(sys);
    terrain.Initialize();
    utils::ChBodyGeometry surface;
    surface.materials.resize(1);
    surface.materials[0].mu = 0.6f;
    surface.materials[0].cr = 0.4f;
    surface.coll_spheres.emplace_back(VNULL, 0.2, 0);
    for (double x : {0.5, -0.5}) {
        auto stop = chrono_types::make_shared<ChBody>();
        stop->SetFixed(true);
        stop->SetPos(ChVector3d(x, 0, hit ? 0.401 : 0.3));
        surface.CreateCollisionShapes(stop, 0, method);
        sys->AddBody(stop);
    }
    for (int i = 1; i <= 10; ++i) {
        const double t = sys->GetChTime();
        terrain.Synchronize(t);
        model.Synchronize(t, DriverInputs{}, terrain);
        terrain.Advance(1e-4);
        model.Advance(1e-4);
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        std::printf("%d,%d,%d", variant, i, (int)sys->GetNumContacts());
        for (auto x : {ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                       ref.GetRot().e2(), ref.GetRot().e3(), vehicle.GetSpeed()})
            std::printf(",%.17g", x);
        std::puts("");
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    for (int i = 0; i < 4; ++i) {
        run<hmmwv::HMMWV_Full>(i);
        run<hmmwv::HMMWV_Reduced>(i + 4);
    }
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    sources+=("$f")
done
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$root" | grep -v -e '^Loaded' > "$out/hmmwv-motion.csv"
