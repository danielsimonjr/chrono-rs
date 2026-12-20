#!/usr/bin/env bash
# Usage: bash fea-bullet-history.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has no header. Each row starts with height and contact count,
# then upper and lower face indices, signed gap, upper-to-lower normal,
# upper witness and lower witness for each contact in callback order.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/history.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include "chrono/collision/ChCollisionModel.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChElementShellBST.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;
using namespace chrono::fea;

constexpr int faces[4][3] = {{0,1,2}, {1,7,2}, {3,4,5}, {4,6,5}};
using Hit = std::array<double, 12>;

struct Report : ChContactContainer::ReportContactCallback {
    std::array<ChContactTriangleXYZ*, 4> triangles{};
    std::vector<Hit> hits;

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double, const ChVector3d&, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        const int upper = first == triangles[0] ? 0 : 1;
        const int lower = second == triangles[2] ? 0 : 1;
        if (first != triangles[upper] || second != triangles[lower + 2])
            throw std::runtime_error("Unexpected contact pair");
        const auto n = plane.GetAxisX();
        if (!(gap < 0. && n.z() < 0. && (b - a - gap*n).Length() < 3e-8))
            throw std::runtime_error("Unexpected contact geometry");
        hits.push_back({double(upper), double(lower), gap, n.x(), n.y(), n.z(),
                        a.x(), a.y(), a.z(), b.x(), b.y(), b.z()});
        return true;
    }
};

int main() {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.);
    auto mesh = std::make_shared<ChMesh>();
    const ChVector3d initial[8] = {{0., 0., .1}, {.25, 0., .1}, {0., .25, .1},
                                   {-1., -1., 0.}, {1.125, -1., 0.}, {-1., 1.125, 0.}, {1.125, 1.125, 0.},
                                   {.25, .25, .1}};
    std::array<std::shared_ptr<ChNodeFEAxyz>, 8> nodes;
    for (int i = 0; i < 8; ++i) {
        nodes[i] = std::make_shared<ChNodeFEAxyz>(initial[i]);
        mesh->AddNode(nodes[i]);
    }

    // Use the same two skins as fea-bullet.sh --patches. The temporary
    // BST elements supply connectivity only. Positions are prescribed.
    auto report = std::make_shared<Report>();
    for (int start : {0, 2}) {
        ChMesh boundary;
        for (int j = start; j < start + 2; ++j) {
            const auto& f = faces[j];
            auto face = std::make_shared<ChElementShellBST>();
            face->SetNodes(nodes[f[0]], nodes[f[1]], nodes[f[2]], nullptr, nullptr, nullptr);
            boundary.AddElement(face);
        }
        auto skin = std::make_shared<ChContactSurfaceMesh>(std::make_shared<ChContactMaterialNSC>());
        skin->AddFacesFromBoundary(boundary, start == 0 ? 1./32. : 3./32., true);
        mesh->AddContactSurface(skin);
        for (int j = start; j < start + 2; ++j) {
            auto triangle = skin->GetTrianglesXYZ().at(j - start);
            for (int k = 0; k < 3; ++k)
                if (triangle->GetNode(k) != nodes[faces[j][k]])
                    throw std::runtime_error("Unexpected triangle winding");
            report->triangles[j] = triangle.get();
        }
    }
    sys.Add(mesh);

    std::cout << std::setprecision(17);
    std::vector<Hit> fresh;
    bool reordered = false;
    for (double height : {.1, 1., 1., .1, .1, 1., 1., 1., .1}) {
        for (int i : {0, 1, 2, 7})
            nodes[i]->SetPos({initial[i].x(), initial[i].y(), height});
        report->hits.clear();
        const auto count = sys.ComputeCollisions();
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (hits.size() != count || (height == 1.) != hits.empty())
            throw std::runtime_error("Unexpected contact count");
        if (!hits.empty()) {
            if (fresh.empty())
                fresh = hits;
            if (!std::is_permutation(fresh.begin(), fresh.end(), hits.begin(), hits.end()))
                throw std::runtime_error("Contact geometry changed on return");
            reordered |= hits != fresh;
        }
        std::cout << height << ',' << count;
        for (const auto& hit : hits)
            for (double value : hit)
                std::cout << ',' << value;
        std::cout << '\n';
    }
    if (!reordered)
        throw std::runtime_error("Expected a change in contact order");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/history.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/history"
"$out/history" > "$out/cpp.csv"
