#!/usr/bin/env bash
# Usage: bash fea-bullet-history.sh BUILD OUT (FEA-enabled shared Chrono_core)
# OUT/cpp.csv has no header. Each row starts with height and contact count,
# then upper and lower face indices, signed gap, upper-to-lower normal,
# upper witness and lower witness for each contact in callback order.
# OUT/array.csv starts with five heights then count and the same hit fields.
# Each skin numbers its faces as 2*k and 2*k+1 for patch k.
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
#include <string>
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
    std::vector<ChContactable*> upper_faces, lower_faces;
    std::vector<Hit> hits;

    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane,
                         double gap, double, const ChVector3d&, const ChVector3d&,
                         ChContactable* first, ChContactable* second, int) override {
        auto u = std::find(upper_faces.begin(), upper_faces.end(), first);
        auto l = std::find(lower_faces.begin(), lower_faces.end(), second);
        if (u == upper_faces.end() || l == lower_faces.end())
            throw std::runtime_error("Unexpected contact orientation");
        const int upper = u - upper_faces.begin();
        const int lower = l - lower_faces.begin();
        if (upper / 2 != lower / 2)
            throw std::runtime_error("Unexpected contact pair");
        const auto n = plane.GetAxisX();
        if (!(gap < 0. && n.z() < 0. && (b - a - gap*n).Length() < 3e-8))
            throw std::runtime_error("Unexpected contact geometry");
        hits.push_back({double(upper), double(lower), gap, n.x(), n.y(), n.z(),
                        a.x(), a.y(), a.z(), b.x(), b.y(), b.z()});
        return true;
    }
};

int main(int argc, char** argv) {
    const bool array = argc == 2 && std::string(argv[1]) == "--array";
    const int patches = array ? 5 : 1;
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0.);
    auto mesh = std::make_shared<ChMesh>();
    const ChVector3d initial[8] = {{0., 0., .1}, {.25, 0., .1}, {0., .25, .1},
                                   {-1., -1., 0.}, {1.125, -1., 0.}, {-1., 1.125, 0.}, {1.125, 1.125, 0.},
                                   {.25, .25, .1}};
    std::vector<std::array<std::shared_ptr<ChNodeFEAxyz>, 8>> nodes(patches);
    for (int k = 0; k < patches; ++k) {
        for (int i = 0; i < 8; ++i) {
            const auto position = initial[i] + ChVector3d(4*k, 0., 0.);
            nodes[k][i] = std::make_shared<ChNodeFEAxyz>(position);
            mesh->AddNode(nodes[k][i]);
        }
    }

    // Use the same two skins as fea-bullet.sh --patches. The temporary
    // BST elements supply connectivity only. Positions are prescribed.
    auto report = std::make_shared<Report>();
    for (int start : {0, 2}) {
        ChMesh boundary;
        for (int j = 0; j < 2*patches; ++j) {
            const auto& f = faces[start + j%2];
            const auto& patch = nodes[j/2];
            auto face = std::make_shared<ChElementShellBST>();
            face->SetNodes(patch[f[0]], patch[f[1]], patch[f[2]], nullptr, nullptr, nullptr);
            boundary.AddElement(face);
        }
        auto skin = std::make_shared<ChContactSurfaceMesh>(std::make_shared<ChContactMaterialNSC>());
        skin->AddFacesFromBoundary(boundary, start == 0 ? 1./32. : 3./32., true);
        mesh->AddContactSurface(skin);
        auto& ids = start == 0 ? report->upper_faces : report->lower_faces;
        for (int j = 0; j < 2*patches; ++j) {
            auto triangle = skin->GetTrianglesXYZ().at(j);
            const auto& f = faces[start + j%2];
            for (int i = 0; i < 3; ++i)
                if (triangle->GetNode(i) != nodes[j/2][f[i]])
                    throw std::runtime_error("Unexpected triangle winding");
            ids.push_back(triangle.get());
        }
    }
    sys.Add(mesh);

    std::cout << std::setprecision(17);
    std::vector<Hit> fresh;
    bool reordered = false;
    const double single[] = {.1, 1., 1., .1, .1, 1., 1., 1., .1};
    for (int t = 0; t < (array ? 12 : 9); ++t) {
        std::vector<double> heights(patches);
        int expected_count = 0;
        for (int k = 0; k < patches; ++k) {
            const int phase = (t+k) % 5;
            const bool lifted = t > 0 && (phase == 1 || phase == 2);
            heights[k] = array ? (lifted ? 1. : .1) : single[t];
            if (heights[k] == .1)
                expected_count += 4;
            for (int i : {0, 1, 2, 7})
                nodes[k][i]->SetPos({initial[i].x() + 4*k, initial[i].y(), heights[k]});
        }
        report->hits.clear();
        const auto count = sys.ComputeCollisions();
        sys.GetContactContainer()->ReportAllContacts(report);
        const auto& hits = report->hits;
        if (hits.size() != count || count != expected_count)
            throw std::runtime_error("Unexpected contact count");
        if (t == 0)
            fresh = hits;
        // Compare against the first query restricted to the current active
        // patches, retaining callback order in the output.
        std::vector<Hit> expected;
        for (const auto& hit : fresh)
            if (heights[static_cast<int>(hit[0])/2] == .1)
                expected.push_back(hit);
        if (!std::is_permutation(expected.begin(), expected.end(), hits.begin(), hits.end()))
            throw std::runtime_error("Contact geometry changed on return");
        reordered |= hits != expected;
        for (double height : heights)
            std::cout << height << ',';
        std::cout << count;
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
"$out/history" --array > "$out/array.csv"
