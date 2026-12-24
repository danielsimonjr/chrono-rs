#!/usr/bin/env bash
# Linux, C++17 and a shared Chrono_core build.
#   bash mesh-viper-box.sh /path/to/chrono-build /path/to/output
#
# The Viper wheel collision mesh (Viper.cpp:232-237 and :372-373: sweep
# 0.005 m, NSC envelope 0.01 m, safe margin 0.005 m) at (0, 0, 0.2479)
# above a fixed 4 x 4 x 0.2 m box centred at (0, 0, -0.1). Bullet narrow
# phase only (ChSystem::ComputeCollisions), no step. Three blocks: Viper's
# values with the box added first, then with the wheel added first, then the
# defaults that ChSystemNSC sets (envelope 0.03 m, margin 0.01 m) with the
# box first. Row kind 0 is the whole mesh, row kind 1 each triangle alone as
# a one-face mesh. Columns: envelope, margin, wheel first (0 or 1), kind, face (-1 for the whole mesh), the nine vertex coordinates of the
# face (zeros for the whole mesh), number of contacts of the query,
# distance, mesh point xyz, box point xyz, normal xyz (from the mesh
# towards the box). A query without contact prints one row with the
# count 0 and zeros in place of the contact.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
cache=$build/CMakeCache.txt
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
compiler=$(setting CMAKE_CXX_COMPILER)
cat > "$out/mesh-viper-box.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
using namespace chrono;
using V = ChVector3d;
struct Report : ChContactContainer::ReportContactCallback {
    ChBody* wheel;
    std::vector<std::string> rows;
    explicit Report(ChBody* w) : wheel(w) {}
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane, double distance, double, const V&,
                         const V&, ChContactable* A, ChContactable*, int) override {
        // The normal points from A to B; report it from the wheel to the box.
        bool first = A == wheel;
        V n = (first ? 1. : -1.) * plane.GetAxisX();
        V p = first ? a : b, q = first ? b : a;
        std::ostringstream o;
        o << std::setprecision(17) << distance << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
          << q.x() << ',' << q.y() << ',' << q.z() << ',' << n.x() << ',' << n.y() << ',' << n.z();
        rows.push_back(o.str());
        return true;
    }
};
struct Block { double envelope, margin; bool wheel_first; };
int run(const Block& block, std::shared_ptr<ChTriangleMeshConnected> mesh, int kind, int face, const std::string& corners) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    // As in the Viper constructor: after the system, which resets both defaults.
    ChCollisionModel::SetDefaultSuggestedEnvelope(block.envelope);
    ChCollisionModel::SetDefaultSuggestedMargin(block.margin);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    auto floor = chrono_types::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->SetPos(V(0, 0, -0.1));
    floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(mat, 4., 4., 0.2));
    floor->EnableCollision(true);
    auto wheel = chrono_types::make_shared<ChBody>();
    wheel->SetPos(V(0, 0, 0.2479));
    wheel->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeTriangleMesh>(mat, mesh, false, false, 0.005));
    wheel->EnableCollision(true);
    sys.AddBody(block.wheel_first ? wheel : floor);
    sys.AddBody(block.wheel_first ? floor : wheel);
    sys.ComputeCollisions();
    auto report = chrono_types::make_shared<Report>(wheel.get());
    sys.GetContactContainer()->ReportAllContacts(report);
    for (const auto& row : report->rows)
        std::cout << block.envelope << ',' << block.margin << ',' << block.wheel_first << ',' << kind << ',' << face << ',' << corners << report->rows.size() << ',' << row << '\n';
    if (report->rows.empty())
        std::cout << block.envelope << ',' << block.margin << ',' << block.wheel_first << ',' << kind << ',' << face << ',' << corners << "0,0,0,0,0,0,0,0,0,0,0\n";
    return 0;
}
int main(int argc, char** argv) {
    auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(argv[1], false, false);
    mesh->RepairDuplicateVertices(1e-9);
    std::cout << std::setprecision(17);
    const auto& v = mesh->GetCoordsVertices();
    const auto& f = mesh->GetIndicesVertices();
    for (const Block& block : {Block{0.01, 0.005, false}, Block{0.01, 0.005, true}, Block{0.03, 0.01, false}}) {
    run(block, mesh, 0, -1, "0,0,0,0,0,0,0,0,0,");
    for (int k = 0; k < (int)f.size(); ++k) {
        auto one = chrono_types::make_shared<ChTriangleMeshConnected>();
        one->GetCoordsVertices() = {v[f[k].x()], v[f[k].y()], v[f[k].z()]};
        one->GetIndicesVertices() = {ChVector3i(0, 1, 2)};
        std::ostringstream corners;
        corners << std::setprecision(17);
        for (const auto& p : one->GetCoordsVertices())
            corners << p.x() << ',' << p.y() << ',' << p.z() << ',';
        run(block, one, 1, k, corners.str());
    }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$root/src/chrono_thirdparty/yaml-cpp/include" \
    "$out/mesh-viper-box.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-viper-box"
"$out/mesh-viper-box" "$root/data/robot/viper/col/viper_wheel.obj" > "$out/mesh-viper-box.csv"
