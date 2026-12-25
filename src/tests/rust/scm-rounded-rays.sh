#!/usr/bin/env bash
# Usage: bash src/tests/rust/scm-rounded-rays.sh BUILD OUT (shared Chrono_core)
# Vertical rays of ChCollisionSystemBullet::RayHit, as SCMLoader casts them, against a ChCollisionShapeTriangleMesh of
# one triangle with a sweep radius of 5 mm, for an envelope of 0 and of 10 mm. The triangles are level, at 45 degrees,
# vertical, thin and in a general position, each with both windings. The rays go up from z = -1 on a lattice that covers
# the triangle and the radius around it, and through the corners and the middles of the edges.
# OUT/cpp.csv, headerless, 17 significant digits: a row "0,triangle,winding,envelope,9 corner coordinates" and then its
# rays "1,x,y,hit,z,normal z" with zeros without a hit.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rays.cpp" <<'CPP'
#include <algorithm>
#include <cstdio>
#include <vector>
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

int main() {
    const double sweep = 0.005;
    const std::vector<std::vector<ChVector3d>> triangles = {
        {{0, 0, 0.1}, {0.06, 0, 0.1}, {0, 0.05, 0.1}},
        {{0, 0, 0}, {0.06, 0, 0.06}, {0, 0.05, 0}},
        {{0, 0, 0}, {0.06, 0, 0}, {0.02, 0, 0.05}},
        {{0, 0, 0.02}, {0.07, 0.03, 0.03}, {0.035, 0.0155, 0.05}},
        {{0.01, -0.02, 0.04}, {-0.03, 0.04, -0.01}, {0.05, 0.03, 0.02}},
    };
    for (size_t t = 0; t < triangles.size(); ++t)
        for (int winding = 0; winding < 2; ++winding)
            for (double envelope : {0., 0.01}) {
                auto p = triangles[t];
                if (winding)
                    std::swap(p[1], p[2]);
                ChSystemNSC sys;
                sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
                auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
                mesh->GetCoordsVertices() = p;
                mesh->GetIndicesVertices() = {ChVector3i(0, 1, 2)};
                auto body = chrono_types::make_shared<ChBody>();
                body->SetFixed(true);
                body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(
                    chrono_types::make_shared<ChContactMaterialNSC>(), mesh, false, false, sweep));
                body->GetCollisionModel()->SetEnvelope((float)envelope);
                body->EnableCollision(true);
                sys.AddBody(body);
                sys.GetCollisionSystem()->BindAll();
                sys.Update(0., UpdateFlags::UPDATE_ALL);
                sys.GetCollisionSystem()->Run();
                // The envelope of the model is a float.
                std::printf("0,%zu,%d,%.17g", t, winding, (double)body->GetCollisionModel()->GetEnvelope());
                for (auto& v : p)
                    std::printf(",%.17g,%.17g,%.17g", v.x(), v.y(), v.z());
                std::printf("\n");
                auto low = p[0], high = p[0];
                for (auto& v : p)
                    for (int k = 0; k < 2; ++k) {
                        low[k] = std::min(low[k], v[k]);
                        high[k] = std::max(high[k], v[k]);
                    }
                std::vector<ChVector3d> rays;
                for (double x = low.x() - 0.0171; x < high.x() + 0.018; x += 0.0089)
                    for (double y = low.y() - 0.0167; y < high.y() + 0.018; y += 0.0097)
                        rays.push_back({x, y, 0});
                for (int i = 0; i < 3; ++i) {
                    rays.push_back(p[i]);
                    rays.push_back(0.5 * (p[i] + p[(i + 1) % 3]));
                }
                for (auto& r : rays) {
                    ChCollisionSystem::ChRayhitResult hit;
                    sys.GetCollisionSystem()->RayHit({r.x(), r.y(), -1}, {r.x(), r.y(), 1}, hit);
                    std::printf("1,%.17g,%.17g,%d,%.17g,%.17g\n", r.x(), r.y(), hit.hit, hit.hit ? hit.abs_hitPoint.z() : 0.,
                                hit.hit ? hit.abs_hitNormal.z() : 0.);
                }
            }
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$out/rays.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/rays"
"$out/rays" > "$out/cpp.csv"
