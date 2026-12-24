#!/usr/bin/env bash
# Usage: bash track-visual.sh BUILD OUT
# (shared Chrono_core and Chrono_vehicle)
# The visual models that ChTrackAssembly gives its bodies and links with VisualizationType::PRIMITIVES, for the
# M113 single-pin, double-pin and band bushing assemblies, the M113_RS distance assembly, the rotational and
# rollers assemblies of rust/tests and the two-connector assembly: every body of the ChTrackTestRig except the
# shoes from index 3 on, the tensioner and the shocks. Members are read with -fno-access-control.
# Headerless cpp.csv, the kind first:
#   0, case, body, shape number, type, frame position xyz and rotation wxyz, size (3), color flag, red, green, blue
#      types: 0 sphere (radius), 1 box (lengths), 2 cylinder (radius, height), 3 line path (piece count),
#      4 triangle mesh (vertex count, face count); the color flag is 0 without a material
#   1, case, body, shape number, vertex, xyz of a triangle mesh
#   2, case, body, shape number, face, its three vertices
#   3, case, link (0 tensioner, i + 1 shock of suspension i), type (0 segment, 1 spring), radius, resolution, turns
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/visual.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChDistanceIdler.h"
#include "chrono_vehicle/tracked_vehicle/idler/ChTranslationalIdler.h"
#include "chrono_vehicle/tracked_vehicle/suspension/ChTranslationalDamperSuspension.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    for (int test = 0; test + 3 < argc; test++) {
        const std::string file = argv[3 + test];
        ChTrackTestRig rig(ReadTrackAssemblyJSON(file[0] == '/' ? file : GetVehicleDataFile(file)), true,
                           ChContactMethod::NSC);
        auto track = rig.GetTrackAssembly();
        const auto vis = VisualizationType::PRIMITIVES;
        track->SetSprocketVisualizationType(vis);
        track->SetIdlerVisualizationType(vis);
        track->SetSuspensionVisualizationType(vis);
        track->SetIdlerWheelVisualizationType(vis);
        track->SetRoadWheelVisualizationType(vis);
        track->SetRollerVisualizationType(vis);
        track->SetTrackShoeVisualizationType(vis);
        const auto& bodies = rig.GetSystem()->GetBodies();
        size_t first = 0, last = bodies.size() - track->GetNumTrackSuspensions();
        for (size_t i = 0; i < bodies.size(); i++) {
            if (bodies[i] == track->GetTrackShoe(3)->GetShoeBody())
                first = i;
        }
        for (size_t i = 1; i < last && i < first; i++) {
            auto model = bodies[i]->GetVisualModel();
            if (!model)
                continue;
            int n = 0;
            for (const auto& instance : model->GetShapeInstances()) {
                auto shape = instance.shape;
                int type = -1;
                double a = 0, b = 0, c = 0;
                std::shared_ptr<ChTriangleMeshConnected> mesh;
                if (auto s = std::dynamic_pointer_cast<ChVisualShapeSphere>(shape)) {
                    type = 0;
                    a = s->GetRadius();
                } else if (auto s = std::dynamic_pointer_cast<ChVisualShapeBox>(shape)) {
                    type = 1;
                    a = s->GetLengths().x();
                    b = s->GetLengths().y();
                    c = s->GetLengths().z();
                } else if (auto s = std::dynamic_pointer_cast<ChVisualShapeCylinder>(shape)) {
                    type = 2;
                    a = s->GetRadius();
                    b = s->GetHeight();
                } else if (auto s = std::dynamic_pointer_cast<ChVisualShapeLine>(shape)) {
                    type = 3;
                    a = double(std::dynamic_pointer_cast<ChLinePath>(s->GetLineGeometry())->GetSubLinesCount());
                } else if (auto s = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(shape)) {
                    type = 4;
                    mesh = s->GetMesh();
                    a = double(mesh->GetCoordsVertices().size());
                    b = double(mesh->GetIndicesVertices().size());
                }
                const auto& p = instance.frame.GetPos();
                const auto& q = instance.frame.GetRot();
                bool colored = shape->GetNumMaterials() > 0;
                auto color = colored ? shape->GetMaterial(0)->GetDiffuseColor() : ChColor(0, 0, 0);
                csv << 0 << ',' << test << ',' << i << ',' << n << ',' << type << ',' << p.x() << ',' << p.y() << ','
                    << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << ',' << a << ','
                    << b << ',' << c << ',' << int(colored) << ',' << color.R << ',' << color.G << ',' << color.B
                    << '\n';
                if (mesh) {
                    int k = 0;
                    for (const auto& v : mesh->GetCoordsVertices())
                        csv << 1 << ',' << test << ',' << i << ',' << n << ',' << k++ << ',' << v.x() << ',' << v.y()
                            << ',' << v.z() << '\n';
                    k = 0;
                    for (const auto& f : mesh->GetIndicesVertices())
                        csv << 2 << ',' << test << ',' << i << ',' << n << ',' << k++ << ',' << f.x() << ',' << f.y()
                            << ',' << f.z() << '\n';
                }
                n++;
            }
        }
        auto link = [&](size_t id, std::shared_ptr<ChLinkBase> l) {
            for (const auto& instance : l->GetVisualModel()->GetShapeInstances()) {
                auto s = std::dynamic_pointer_cast<ChVisualShapeSpring>(instance.shape);
                csv << 3 << ',' << test << ',' << id << ',' << int(bool(s)) << ',' << (s ? s->GetRadius() : 0) << ','
                    << (s ? s->GetResolution() : 0) << ',' << (s ? s->GetTurns() : 0) << '\n';
            }
        };
        if (auto idler = std::dynamic_pointer_cast<ChTranslationalIdler>(track->GetIdler()))
            link(0, idler->m_tensioner);
        else
            link(0, std::dynamic_pointer_cast<ChDistanceIdler>(track->GetIdler())->m_tensioner);
        for (size_t i = 0; i < track->GetNumTrackSuspensions(); i++) {
            auto s = std::dynamic_pointer_cast<ChTranslationalDamperSuspension>(track->GetTrackSuspension(i));
            if (s && s->m_has_shock)
                link(i + 1, s->m_shock);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG ${CH_REF_ABI_FLAGS:-} -fno-access-control -I"$root/src" -I"$build" \
    -I"$root/src/chrono/collision/bullet" -isystem "$eigen" "$out/visual.cpp" -L"$build/lib" \
    -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/visual"
"$out/visual" "$out/cpp.csv" "$repo/data" M113/track_assembly/M113_TrackAssemblySinglePin_Left.json \
    M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json \
    M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json \
    M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json \
    "$repo/rust/tests/track-rig-rotational.json" "$repo/rust/tests/track-rig-rollers.json" \
    "$repo/rust/tests/track-rig-double-two.json" > "$out/log.txt"
