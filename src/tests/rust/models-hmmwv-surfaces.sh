#!/usr/bin/env bash
# Usage: bash models-hmmwv-surfaces.sh BUILD OUT (requires Chrono_vehicle and FEA)
# HMMWV::Initialize, SMC. One row per wheel in FL FR RL RR order.
# Custom surfaces retry on the same wrapper after rejected families -1 and 15.
# This only tests validation before first installation, not arbitrary rollback or reinitialization.
# Columns: reduced, tire (0 ANCF, 1 lumped, 2 Reissner), setter (-1 default, 0 cloud, 1 mesh),
# wheel index, actual surface (0 cloud, 1 mesh), size in m, requested family, nodes, elements,
# rim nodes, contact primitives, and first node position xyz in m. The diagnostic on stderr
# distinguishes the requested family from the family of the collision model itself.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-hmmwv-surfaces.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <utility>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFEATire.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"
using namespace chrono;
using namespace chrono::vehicle;

template <class H>
std::pair<size_t, size_t> run(int kind, int surface, bool reduced) {
    ChSystemSMC system;
    H model(&system);
    TireModelType types[] = {TireModelType::ANCF, TireModelType::ANCF_LUMPED, TireModelType::REISSNER};
    model.SetTireType(types[kind]);
    if (surface >= 0) {
        auto type = surface ? ChTire::ContactSurfaceType::TRIANGLE_MESH : ChTire::ContactSurfaceType::NODE_CLOUD;
        for (int family : {-1, 15}) {
            model.SetTireContactSurfaceType(type, 0.006, family);
            try {
                model.Initialize();
                throw std::runtime_error("HMMWV accepted invalid FEA family");
            } catch (const std::invalid_argument&) {
                if (!system.GetBodies().empty() || !system.GetLinks().empty() || !system.GetMeshes().empty())
                    throw std::runtime_error("Rejected FEA family left parts in the caller's system");
            }
        }
        model.SetTireContactSurfaceType(type, 0.006, 7);
    }
    model.Initialize();
    for (int i = 0; i < 4; ++i) {
        auto tire = std::dynamic_pointer_cast<ChFEATire>(model.GetVehicle().GetTire(i / 2, i % 2 ? RIGHT : LEFT));
        auto mesh = tire->GetMesh();
        auto cloud = std::dynamic_pointer_cast<fea::ChContactSurfaceNodeCloud>(tire->GetContactSurface());
        auto faces = std::dynamic_pointer_cast<fea::ChContactSurfaceMesh>(tire->GetContactSurface());
        auto count = cloud ? cloud->GetNumNodes() + cloud->GetNumNodesRot() : faces->GetNumTriangles();
        auto node = mesh->GetNode(0);
        auto p = kind == 2 ? std::dynamic_pointer_cast<fea::ChNodeFEAxyzrot>(node)->GetPos()
                           : std::dynamic_pointer_cast<fea::ChNodeFEAxyz>(node)->GetPos();
        std::printf("%d,%d,%d,%d,%d,%.17g,%d,%d,%d,%d,%d,%.17g,%.17g,%.17g\n", reduced, kind, surface, i,
                    int(bool(faces)), tire->m_contact_surface_dim, tire->m_collision_family, mesh->GetNumNodes(),
                    mesh->GetNumElements(), int(tire->m_connections.size() + tire->m_connectionsF.size()), count,
                    p.x(), p.y(), p.z());
        auto collision = cloud ? (cloud->GetNumNodes() ? cloud->GetNodes()[0]->GetCollisionModel()
                                                       : cloud->GetNodesRot()[0]->GetCollisionModel())
                               : (faces->GetTrianglesXYZ().empty() ? faces->GetTrianglesXYZRot()[0]->GetCollisionModel()
                                                                   : faces->GetTrianglesXYZ()[0]->GetCollisionModel());
        std::fprintf(stderr, "kind %d surface %d wheel %d requested %d actual %d collidesWithRequested %d\n",
                     kind, surface, i, tire->m_collision_family, collision->GetFamily(),
                     collision->CollidesWith(tire->m_collision_family));
        if (collision->GetFamily() != tire->m_collision_family || !collision->CollidesWith(tire->m_collision_family))
            std::exit(EXIT_FAILURE);
    }
    return {system.GetBodies().size(), system.GetLinks().size()};
}
int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    for (int kind = 0; kind < 3; ++kind) {
        auto full = run<hmmwv::HMMWV_Full>(kind, -1, false);
        auto reduced = run<hmmwv::HMMWV_Reduced>(kind, -1, true);
        for (int surface : {0, 1}) {
            if (run<hmmwv::HMMWV_Full>(kind, surface, false) != full ||
                run<hmmwv::HMMWV_Reduced>(kind, surface, true) != reduced)
                throw std::runtime_error("Retry after rejected family changed the HMMWV assembly");
        }
    }
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/hmmwv/*.cpp "$models"/hmmwv/*/*.cpp; do
    sources+=("$f")
done
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS -I"$root/src" -I"$root/src/tests/rust" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
OMP_NUM_THREADS=1 "$tmp/run" "$root" | grep -E '^[01],' > "$out/models-hmmwv-surfaces.csv"
test "$(wc -l < "$out/models-hmmwv-surfaces.csv")" = 72
