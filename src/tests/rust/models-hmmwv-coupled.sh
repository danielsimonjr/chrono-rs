#!/usr/bin/env bash
# Usage: bash models-hmmwv-coupled.sh BUILD OUT (requires Chrono_vehicle and FEA)
# For each grid (5/1/1/2 then 10/1/2/2), HMMWV_Reduced then HMMWV_Full (16 rows each).
# First grid: node clouds then triangle surfaces. Second grid: node clouds only.
# Each run uses four coarse ANCF4 lumped tires with and without ground contact.
# Fields: raised box, step, wheel (FL FR RL RR), lowest node, total contacts,
# ground Fz (N), xyz vectors for hub position, hub velocity, rim node 0 velocity,
# lowest node position and velocity, all in world axes (m, m/s).
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-hmmwv-coupled.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_ANCF4LumpedTire.h"
using namespace chrono;
using namespace chrono::vehicle;
template <class T>
void run(bool hit, bool triangles = false) {
    T model;
    model.SetContactMethod(ChContactMethod::SMC);
    model.SetTireType(TireModelType::ANCF_LUMPED);
    using Surface = ChTire::ContactSurfaceType;
    model.SetTireContactSurfaceType(triangles ? Surface::TRIANGLE_MESH : Surface::NODE_CLOUD, 0.01, 7);
    model.Initialize();
    auto sys = model.GetSystem();
    auto& vehicle = model.GetVehicle();
    sys->SetSolver(std::make_shared<ChSolverSparseLU>());
    sys->SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    RigidTerrain terrain(sys);
    terrain.Initialize();
    auto ground = std::make_shared<ChBody>();
    ground->SetFixed(true);
    ground->SetPos(ChVector3d(-1., 0., hit ? 0.45 : -0.1));
    utils::ChBodyGeometry surface;
    surface.materials.resize(1);
    surface.materials[0].mu = 0.6f;
    surface.materials[0].cr = 0.4f;
    surface.materials[0].Y = 2e5f;
    surface.coll_boxes.emplace_back(VNULL, QUNIT, ChVector3d(10., 10., 0.2), 0);
    surface.CreateCollisionShapes(ground, 0, ChContactMethod::SMC);
    sys->AddBody(ground);
    for (int k = 1; k <= 2; ++k) {
        model.Synchronize(sys->GetChTime(), DriverInputs{}, terrain);
        model.Advance(1e-5);
        for (int i = 0; i < 4; ++i) {
            auto side = i % 2 ? RIGHT : LEFT;
            auto hub = vehicle.GetAxle(i / 2)->m_wheels[side]->GetSpindle();
            auto mesh = std::dynamic_pointer_cast<ChFEATire>(vehicle.GetTire(i / 2, side))->GetMesh();
            auto node = [&](int n) { return std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(mesh->GetNode(n)); };
            int idx = 0;
            for (int n = 1; n < mesh->GetNumNodes(); ++n)
                if (node(n)->GetPos().z() < node(idx)->GetPos().z())
                    idx = n;
            std::printf("%d,%d,%d,%d,%d,%.17g", hit, k, i, idx, sys->GetNumContacts(), ground->GetContactForce().z());
            for (auto p : {hub->GetPos(), hub->GetPosDt(), node(0)->GetPosDt(), node(idx)->GetPos(), node(idx)->GetPosDt()})
                std::printf(",%.17g,%.17g,%.17g", p.x(), p.y(), p.z());
            std::puts("");
        }
    }
}
int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    run<hmmwv::HMMWV_Reduced>(false);
    run<hmmwv::HMMWV_Reduced>(true);
    run<hmmwv::HMMWV_Full>(false);
    run<hmmwv::HMMWV_Full>(true);
    if (argc == 3) {
        run<hmmwv::HMMWV_Reduced>(false, true);
        run<hmmwv::HMMWV_Reduced>(true, true);
        run<hmmwv::HMMWV_Full>(false, true);
        run<hmmwv::HMMWV_Full>(true, true);
    }
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++17 -O1 -DNDEBUG -fno-access-control -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS
       -I"$root/src" -I"$root/src/tests/rust" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
objects=()
for f in "$tmp/main.cpp" "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    [[ "$f" == "$models/hmmwv/HMMWV.cpp" ]] && continue
    obj="$tmp/${#objects[@]}.o"
    "${CXX:-$compiler}" "${flags[@]}" -c "$f" -o "$obj"
    objects+=("$obj")
done
# The wrapper does not expose the tire resolution. Set it between tire
# construction and InitializeTire in a temporary copy, leaving all other
# wrapper choices and the Chrono vehicle/FEA implementations unchanged.
for grid in '5, 1, 1, 2' '10, 1, 2, 2'; do
    sed '/auto tire_.. = .*make_shared<HMMWV_ANCF4LumpedTire>/s/auto \(tire_..\).*/& \1->SetMeshResolution('"$grid"');/' \
        "$models/hmmwv/HMMWV.cpp" > "$tmp/HMMWV.cpp"
    test "$(grep -Fc "SetMeshResolution($grid)" "$tmp/HMMWV.cpp")" = 4
    "${CXX:-$compiler}" "${flags[@]}" "$tmp/HMMWV.cpp" "${objects[@]}" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
    options=()
    if [[ "$grid" == '5, 1, 1, 2' ]]; then options+=(triangles); fi
    OMP_NUM_THREADS=1 "$tmp/run" "$root" "${options[@]}" | grep -E '^[01],' >> "$tmp/rows.csv"
done
test "$(wc -l < "$tmp/rows.csv")" = 96
mv "$tmp/rows.csv" "$out/models-hmmwv-coupled.csv"
