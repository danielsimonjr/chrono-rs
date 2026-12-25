#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-road-ground.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-road-ground.csv: the ground body that Initialize of the real
# RandomSurfaceTerrain and ObsModTerrain builds (EnableCollisionMesh and
# VisualisationType), and the contacts of a sphere on it.
# Every row starts with the case and a kind:
#   shape: index, type (ChCollisionShape::Type), position xyz, then the box lengths
#          or, for a mesh, the sweep radius, the vertices, the faces
#   visual: index, type (0 mesh, 1 line, 2 box), name (0 none, 1 ISO_track, 2 left
#          curve, 3 right curve), color rgb, position xyz, then the box lengths, the
#          render points and knots of a line, or the vertices and faces of a mesh
#   vertex: index, xyz, normal xyz of the mesh (every vertex)
#   face: index, three vertex indices, three normal indices (every face)
#   knot: 2 left or 3 right, index, xyz of each curve
#   sphere: index, center xyz; then one row per contact of that sphere:
#   contact: sphere, normal xyz (from the ground), distance, point on ground xyz
# Cases 0 to 2: a 6 m x 4 m RandomSurfaceTerrain at height 0.25, class C without
# correlation: MESH and no collision, LINES and collision with a 5 m start lane and
# a sweep radius of 0.01 m, NONE and collision alone.
# Cases 3 to 6: ObsModTerrain at height 0.5: a 150 degree mound with MESH, collision
# and a 4 m start lane, a 215 degree trench with collision alone, a flat road with
# NONE and a start lane, and a mound with NONE and no collision.
# Case 7: case 3 at height 0, where the mesh and the boxes are in line.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-road-ground.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
// Read the private mesh and curves.
#define private public
#include "chrono/geometry/ChLineBezier.h"
#include "chrono/assets/ChVisualShapes.h"
#include "chrono_vehicle/terrain/RandomSurfaceTerrain.cpp"
#include "chrono_vehicle/terrain/ObsModTerrain.cpp"
#undef private

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;

void V(const ChVector3d& v) {
    out << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

class Contacts : public ChContactContainer::ReportContactCallback {
  public:
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& A, double distance, double, const ChVector3d&,
                         const ChVector3d&, ChContactable* a, ChContactable* b, int) override {
        bool first = a == ground;
        if (first || b == ground) {
            out << id << ",contact," << sphere;
            V(first ? A.GetAxisX() : -A.GetAxisX());
            out << ',' << distance;
            V(first ? pA : pB);
            out << '\n';
        }
        return true;
    }
    ChContactable* ground;
    int id, sphere;
};

template <class Terrain>
void Dump(int id, ChSystem& sys, Terrain& t, const std::vector<ChVector3d>& spheres) {
    auto ground = t.m_ground;
    int k = 0;
    if (auto model = ground->GetCollisionModel()) {
        for (auto& s : model->GetShapeInstances()) {
            out << id << ",shape," << k++ << ',' << int(s.shape->GetType());
            V(s.frame.GetPos());
            if (auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(s.shape))
                V(box->GetLengths());
            if (auto mesh = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(s.shape))
                out << ',' << mesh->GetRadius() << ',' << t.m_mesh->GetNumVertices() << ',' << mesh->GetMesh()->GetNumTriangles();
            out << '\n';
        }
    }
    k = 0;
    for (auto& s : ground->GetVisualModel()->GetShapeInstances()) {
        auto c = s.shape->GetColor();
        auto Name = [](const std::string& n) {
            return n == "ISO_track" ? 1 : n.find("left") != std::string::npos ? 2 : n.find("right") != std::string::npos ? 3 : 0;
        };
        auto Row = [&](int type, const std::string& name) {
            out << id << ",visual," << k++ << ',' << type << ',' << Name(name) << ',' << c.R << ',' << c.G << ',' << c.B;
            V(s.frame.GetPos());
        };
        if (auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape)) {
            Row(0, mesh->GetName());
            out << ',' << mesh->GetMesh()->GetNumVertices() << ',' << mesh->GetMesh()->GetNumTriangles();
        } else if (auto line = std::dynamic_pointer_cast<ChVisualShapeLine>(s.shape)) {
            Row(1, line->GetName());
            auto curve = std::dynamic_pointer_cast<ChLineBezier>(line->GetLineGeometry())->m_path;
            out << ',' << line->GetNumRenderPoints() << ',' << curve->GetNumPoints() << '\n';
            for (size_t i = 0; i < curve->GetNumPoints(); i++) {
                out << id << ",knot," << Name(line->GetName()) << ',' << i;
                V(curve->GetPoint(i));
                out << (i + 1 < curve->GetNumPoints() ? "\n" : "");
            }
        } else if (auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape)) {
            Row(2, "");
            V(box->GetLengths());
        } else {
            throw std::runtime_error("unknown visual shape");
        }
        out << '\n';
    }
    if (t.m_mesh) {
        auto& v = t.m_mesh->GetCoordsVertices();
        auto& n = t.m_mesh->GetCoordsNormals();
        for (size_t i = 0; i < v.size(); i++) {
            out << id << ",vertex," << i;
            V(v[i]);
            V(n[i]);
            out << '\n';
        }
        auto& f = t.m_mesh->GetIndicesVertices();
        auto& m = t.m_mesh->GetIndicesNormals();
        for (size_t i = 0; i < f.size(); i++)
            out << id << ",face," << i << ',' << f[i].x() << ',' << f[i].y() << ',' << f[i].z() << ',' << m[i].x() << ',' << m[i].y() << ','
                << m[i].z() << '\n';
    }
    if (spheres.empty())
        return;
    auto ball = chrono_types::make_shared<ChBody>();
    ball->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(chrono_types::make_shared<ChContactMaterialSMC>(), 0.25));
    ball->EnableCollision(true);
    sys.AddBody(ball);
    for (size_t i = 0; i < spheres.size(); i++) {
        ball->SetPos(spheres[i]);
        ball->SyncCollisionModels();
        sys.ComputeCollisions();
        out << id << ",sphere," << i;
        V(spheres[i]);
        out << '\n';
        auto report = chrono_types::make_shared<Contacts>();
        report->ground = ground.get();
        report->id = id;
        report->sphere = int(i);
        sys.GetContactContainer()->ReportAllContacts(report);
    }
}

std::shared_ptr<ChContactMaterial> Material() {
    return chrono_types::make_shared<ChContactMaterialSMC>();
}

void Random(int id, RandomSurfaceTerrain::VisualisationType type, bool collision, double length, double radius) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    RandomSurfaceTerrain t(&sys, 6.0, 4.0, 0.25, 0.8f);
    if (collision)
        t.EnableCollisionMesh(Material(), length, radius);
    t.Initialize(RandomSurfaceTerrain::SurfaceType::ISO8608_C_NOCORR, 2.0, type);
    std::vector<ChVector3d> spheres;
    if (collision)
        // Over the lane of the mesh, off its side, and on the start lane.
        spheres = {{3.03, 0.07, 0.24}, {1.52, -1.4, 0.24}, {3, 2.6, 0.24}, {-2, 0.5, 0.49}, {-5.5, 0, 0.49}};
    Dump(id, sys, t, spheres);
}

void Obstacle(int id, ObsModTerrain::VisualisationType type, double height, double angle, double length, double relief, bool collision,
              double start) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    ObsModTerrain t(&sys, height, 0.8f, angle, length, relief);
    // The constructor leaves this member unset (ObsModTerrain.cpp:37); false is
    // the documented default.
    t.m_collision_mesh = false;
    if (collision)
        t.EnableCollisionMesh(Material(), start, 0.005);
    t.Initialize(type);
    std::vector<ChVector3d> spheres;
    if (collision) {
        double x = t.GetXObstacleEnd();
        // On the first ramp, on the middle, on the start lane and on the end lane.
        double ramp = t.m_x[1] / 2, top = t.m_Q(1, 1);
        spheres = {{ramp, 0.13, top / 2 + 0.24}, {x / 2, -0.37, top + 0.24}, {-2, 0.5, height + 0.24}, {x + 4, 0.5, height + 0.24}};
    }
    Dump(id, sys, t, spheres);
}

int main(int argc, char** argv) {
    if (argc != 2)
        throw std::runtime_error("usage: reference OUT");
    out.open(argv[1]);
    out << std::setprecision(17);
    using R = RandomSurfaceTerrain::VisualisationType;
    using O = ObsModTerrain::VisualisationType;
    Random(0, R::MESH, false, 0, 0);
    Random(1, R::LINES, true, 5, 0.01);
    Random(2, R::NONE, true, 0, 0);
    Obstacle(3, O::MESH, 0.5, 150, 6, 0.6, true, 4);
    Obstacle(4, O::NONE, 0.5, 215, 3, 0.4, true, 0);
    Obstacle(5, O::NONE, 0.5, 180, 3, 0, true, 4);
    Obstacle(6, O::NONE, 0.5, 150, 6, 0.6, false, 0);
    Obstacle(7, O::MESH, 0, 150, 6, 0.6, true, 4);
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/terrain-road-ground.csv"
