#!/usr/bin/env bash
# Usage: bash models-hmmwv-coupled.sh BUILD OUT [--filters|--stock|--axles|--stock-step|--full-step|--stock-triangles|--full-triangles] (requires Chrono_vehicle and FEA)
# --axles runs one Reduced step on a raised box with the front tires at
# stock lumped resolution and the rear pair coarsened to 5/1/1/2.
# --stock-step and --full-step use the same box on Reduced and Full respectively, two consecutive advances on four stock lumped tires.
# --stock-triangles and --full-triangles use the same two steps with swept triangle surfaces.
# --stock uses the unmodified tire classes and only computes initial contact.
# Fields: 0 lumped / 1 layered / 2 Reissner, full, triangles, raised, count, ground Fxyz (N).
# --filters requires the #735 FEA family fix. It verifies the three filtered
# replay cases against the checked-in rows and leaves the full CSV unchanged.
# For each grid (lumped 5/1/1/2 and 10/1/2/2, layered ANCF4 then Reissner 5/1/1/1), HMMWV_Reduced then HMMWV_Full (16 rows each).
# Each grid runs node clouds followed by swept triangle surfaces.
# Each run uses four coarse shell tires with and without ground contact.
# Fields: raised box, step, wheel (FL FR RL RR), lowest node, total contacts,
# ground Fz (N), xyz vectors for hub position, hub velocity, rim node 0 velocity,
# lowest node position and velocity, all in world axes (m, m/s).
set -euo pipefail
[[ $# == 2 || $# == 3 ]] || exit 2
output=
case ${3:-} in
    --stock-step) output=models-hmmwv-stock-step.csv ;;
    --full-step) output=models-hmmwv-full-stock-step.csv ;;
    --stock-triangles) output=models-hmmwv-stock-triangles.csv ;;
    --full-triangles) output=models-hmmwv-full-stock-triangles.csv ;;
    ''|--filters|--axles|--stock) ;;
    *) exit 2 ;;
esac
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
#include "chrono/fea/ChNodeFEAxyzrot.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_ANCF4LumpedTire.h"
using namespace chrono;
using namespace chrono::vehicle;
template <class T, class Node>
void run(bool hit, bool triangles, TireModelType kind, int excluded = -1, int stock = -1, int steps = 2) {
    T model;
    model.SetContactMethod(ChContactMethod::SMC);
    model.SetTireType(kind);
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
    ground->SetPos(ChVector3d(-1., 0., (hit || excluded >= 0) ? 0.45 : -0.1));
    utils::ChBodyGeometry surface;
    surface.materials.resize(1);
    surface.materials[0].mu = 0.6f;
    surface.materials[0].cr = 0.4f;
    surface.materials[0].Y = 2e5f;
    surface.coll_boxes.emplace_back(VNULL, QUNIT, ChVector3d(10., 10., 0.2), 0);
    surface.CreateCollisionShapes(ground, 0, ChContactMethod::SMC);
    if (excluded >= 0)
        ground->GetCollisionModel()->DisallowCollisionsWith(excluded);
    sys->AddBody(ground);
    if (stock >= 0) {
        model.Synchronize(0., DriverInputs{}, terrain);
        sys->ComputeCollisions();
        sys->GetContactContainer()->ComputeContactForces();
        const auto force = ground->GetContactForce();
        std::printf("%d,%d,%d,%d,%d,%.17g,%.17g,%.17g\n", stock / 2, stock % 2, int(triangles), int(hit),
                    int(sys->GetNumContacts()), force.x(), force.y(), force.z());
        return;
    }
    for (int k = 1; k <= steps; ++k) {
        model.Synchronize(sys->GetChTime(), DriverInputs{}, terrain);
        model.Advance(1e-5);
        for (int i = 0; i < 4; ++i) {
            auto side = i % 2 ? RIGHT : LEFT;
            auto hub = vehicle.GetAxle(i / 2)->m_wheels[side]->GetSpindle();
            auto mesh = std::dynamic_pointer_cast<ChFEATire>(vehicle.GetTire(i / 2, side))->GetMesh();
            auto node = [&](int n) { return std::dynamic_pointer_cast<Node>(mesh->GetNode(n)); };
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
template <class Node>
void compare(TireModelType kind) {
    for (bool triangles : {false, true}) {
        for (bool hit : {false, true})
            run<hmmwv::HMMWV_Reduced, Node>(hit, triangles, kind);
        for (bool hit : {false, true})
            run<hmmwv::HMMWV_Full, Node>(hit, triangles, kind);
    }
}

template <class T, class Node>
void check_filters(bool triangles, TireModelType kind) {
    // All three boxes are raised. Column 0 denotes the expected contact state.
    run<T, Node>(false, triangles, kind, 7);
    run<T, Node>(true, triangles, kind, 0);
    run<T, Node>(true, triangles, kind);
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    const std::string option = argc == 3 ? argv[2] : "";
    if (option == "--full-step" || option == "--full-triangles") {
        run<hmmwv::HMMWV_Full, fea::ChNodeFEAxyz>(true, option == "--full-triangles", TireModelType::ANCF_LUMPED);
    } else if (option == "--stock-step" || option == "--stock-triangles") {
        run<hmmwv::HMMWV_Reduced, fea::ChNodeFEAxyz>(true, option == "--stock-triangles", TireModelType::ANCF_LUMPED);
    } else if (option == "--axles") {
        run<hmmwv::HMMWV_Reduced, fea::ChNodeFEAxyz>(true, false, TireModelType::ANCF_LUMPED, -1, -1, 1);
    } else if (argc == 5) {
        int index = std::stoi(argv[2]);
        bool triangles = std::stoi(argv[3]);
        bool hit = std::stoi(argv[4]);
        TireModelType kinds[] = {TireModelType::ANCF_LUMPED, TireModelType::ANCF, TireModelType::REISSNER};
        if (index % 2)
            run<hmmwv::HMMWV_Full, fea::ChNodeFEAxyz>(hit, triangles, kinds[index / 2], -1, index);
        else
            run<hmmwv::HMMWV_Reduced, fea::ChNodeFEAxyz>(hit, triangles, kinds[index / 2], -1, index);
    } else if (argc > 2 && std::string(argv[2]) == "--filters") {
        check_filters<hmmwv::HMMWV_Reduced, fea::ChNodeFEAxyz>(false, TireModelType::ANCF_LUMPED);
        check_filters<hmmwv::HMMWV_Full, fea::ChNodeFEAxyz>(true, TireModelType::ANCF);
        check_filters<hmmwv::HMMWV_Full, fea::ChNodeFEAxyzrot>(true, TireModelType::REISSNER);
    } else if (argc > 2 && std::string(argv[2]) == "reissner")
        compare<fea::ChNodeFEAxyzrot>(TireModelType::REISSNER);
    else
        compare<fea::ChNodeFEAxyz>(argc > 2 ? TireModelType::ANCF : TireModelType::ANCF_LUMPED);
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++17 -O1 -DNDEBUG -fno-access-control -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS
       -I"$root/src" -I"$root/src/tests/rust" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
objects=()
for f in "$tmp/main.cpp" "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    [[ "$f" == "$models/hmmwv/HMMWV.cpp" ]] && continue
    # Neither multilayer class has a resolution setter. Override just the four
    # division constants in a temporary source file. Keep all plies, materials
    # and inflation pressure intact. The lumped cases use a different class.
    if [[ ${3:-} != --stock && -z $output && ${3:-} != --axles ]] && [[ "$f" == "$models/hmmwv/tire/HMMWV_ANCFTire.cpp" || "$f" == "$models/hmmwv/tire/HMMWV_ReissnerTire.cpp" ]]; then
        sed -E 's/(::m_num_elements_([bst]|bead|sidewall|tread) = )[246];/\11;/; s/::m_div_circumference = 90;/::m_div_circumference = 5;/' \
            "$f" > "$tmp/${f##*/}"
        f="$tmp/${f##*/}"
        test "$(grep -Ec '::m_num_elements_([bst]|bead|sidewall|tread) = 1;|::m_div_circumference = 5;' "$f")" = 4
    fi
    obj="$tmp/${#objects[@]}.o"
    "${CXX:-$compiler}" "${flags[@]}" -c "$f" -o "$obj"
    objects+=("$obj")
done
if [[ ${3:-} == --stock || -n $output ]]; then
    "${CXX:-$compiler}" "${flags[@]}" "$models/hmmwv/HMMWV.cpp" "${objects[@]}" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
    if [[ -n $output ]]; then
        "$tmp/run" "$root" "$3" | grep '^1,[12],' > "$tmp/step.csv"
        test "$(wc -l < "$tmp/step.csv")" = 8
        cp "$tmp/step.csv" "$out/$output"
        exit
    fi
    for model in {0..5}; do
        for triangles in 0 1; do
            for hit in 0 1; do
                "$tmp/run" "$root" "$model" "$triangles" "$hit"
            done
        done
    done | grep -E '^[0-2],' > "$tmp/stock.csv"
    test "$(wc -l < "$tmp/stock.csv")" = 24
    cp "$tmp/stock.csv" "$out/models-hmmwv-stock.csv"
    exit
fi
if [[ ${3:-} == --axles ]]; then
    # Leave both front tires untouched. SetMeshResolution is a per-tire setter.
    sed '/auto tire_R. = .*make_shared<HMMWV_ANCF4LumpedTire>/s/auto \(tire_..\).*/& \1->SetMeshResolution(5, 1, 1, 2);/' \
        "$models/hmmwv/HMMWV.cpp" > "$tmp/HMMWV.cpp"
    test "$(grep -Fc 'SetMeshResolution(5, 1, 1, 2)' "$tmp/HMMWV.cpp")" = 2
    "${CXX:-$compiler}" "${flags[@]}" "$tmp/HMMWV.cpp" "${objects[@]}" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
    "$tmp/run" "$root" --axles | grep '^1,1,' > "$tmp/axles.csv"
    test "$(wc -l < "$tmp/axles.csv")" = 4
    cp "$tmp/axles.csv" "$out/models-hmmwv-axles.csv"
    exit
fi
# The wrapper does not expose the tire resolution. Set it between tire
# construction and InitializeTire in a temporary copy, leaving all other
# wrapper choices and the Chrono vehicle/FEA implementations unchanged.
for grid in '5, 1, 1, 2' '10, 1, 2, 2'; do
    sed '/auto tire_.. = .*make_shared<HMMWV_ANCF4LumpedTire>/s/auto \(tire_..\).*/& \1->SetMeshResolution('"$grid"');/' \
        "$models/hmmwv/HMMWV.cpp" > "$tmp/HMMWV.cpp"
    test "$(grep -Fc "SetMeshResolution($grid)" "$tmp/HMMWV.cpp")" = 4
    "${CXX:-$compiler}" "${flags[@]}" "$tmp/HMMWV.cpp" "${objects[@]}" \
        -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
    if [[ ${3:-} == --filters ]]; then
        # Reduced lumped cloud and Full layered / Reissner triangles.
        # Each block is air, contact, contact (8 wheel-step rows per run).
        reference="$root/rust/tests/models-hmmwv-coupled.csv"
        for start in 1 177 241; do
            sed -n "${start},$((start + 15))p" "$reference" >> "$tmp/expected.csv"
            sed -n "$((start + 8)),$((start + 15))p" "$reference" >> "$tmp/expected.csv"
        done
        OMP_NUM_THREADS=1 "$tmp/run" "$root" --filters | grep -E '^[01],' > "$tmp/filters.csv"
        test "$(wc -l < "$tmp/filters.csv")" = 72
        cmp "$tmp/filters.csv" "$tmp/expected.csv"
        exit 0
    fi
    OMP_NUM_THREADS=1 "$tmp/run" "$root" | grep -E '^[01],' >> "$tmp/rows.csv"
done
OMP_NUM_THREADS=1 "$tmp/run" "$root" layered | grep -E '^[01],' >> "$tmp/rows.csv"
OMP_NUM_THREADS=1 "$tmp/run" "$root" reissner | grep -E '^[01],' >> "$tmp/rows.csv"
test "$(wc -l < "$tmp/rows.csv")" = 256
mv "$tmp/rows.csv" "$out/models-hmmwv-coupled.csv"
