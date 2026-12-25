#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-shapes.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv with the visual and collision shapes that the robot classes of src/chrono_models/robot put on their
# bodies. The first field names the robot and the case.
#   One row per shape, in body order and then in model order:
#     name, body index, layer (0 visual, 1 collision), kind (box, sphere, cylinder, polyline, mesh, hull), three dimensions,
#     frame position xyz, frame rotation wxyz, color flag, red, green, blue, mesh file relative to the data directory.
#     Dimensions: side lengths of a box; radius of a sphere; radius and height of a cylinder; sweep radius of a collision
#     mesh; unused values are 0.
#   One row per body with a collision model: name, body index, 2, family, family mask, collision enabled.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/shapes.h" <<'CPP'
#pragma once
#include <iomanip>
#include <iostream>
#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

inline std::string DataName(const std::string& file) {
    const std::string data = GetChronoDataPath();
    return file.rfind(data, 0) == 0 ? file.substr(data.size()) : file;
}

inline void Row(const std::string& name, int body, int layer, const char* kind, const ChVector3d& d, const ChFrame<>& f) {
    const auto& p = f.GetPos();
    const auto& q = f.GetRot();
    std::cout << name << ',' << body << ',' << layer << ',' << kind << ',' << d.x() << ',' << d.y() << ',' << d.z() << ','
              << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

// Shapes of one body. A convex hull keeps its points and not its file, so its file field is empty.
inline void Dump(const std::string& name, int index, const std::shared_ptr<ChBody>& body) {
    std::cout << std::setprecision(17);
    if (body->GetVisualModel()) {
        for (const auto& item : body->GetVisualModel()->GetShapeInstances()) {
            std::string file;
            if (auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(item.shape)) {
                Row(name, index, 0, "box", box->GetLengths(), item.frame);
            } else if (auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(item.shape)) {
                Row(name, index, 0, "cylinder", ChVector3d(cyl->GetRadius(), cyl->GetHeight(), 0), item.frame);
            } else if (auto ball = std::dynamic_pointer_cast<ChVisualShapeSphere>(item.shape)) {
                Row(name, index, 0, "sphere", ChVector3d(ball->GetRadius(), 0, 0), item.frame);
            } else if (auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(item.shape)) {
                Row(name, index, 0, "mesh", VNULL, item.frame);
                file = DataName(mesh->GetMesh()->GetFileName());
            } else {
                throw std::runtime_error("unknown visual shape");
            }
            const bool colored = item.shape->GetNumMaterials() > 0;
            const ChColor c = colored ? item.shape->GetMaterial(0)->GetDiffuseColor() : ChColor(0, 0, 0);
            std::cout << ',' << colored << ',' << c.R << ',' << c.G << ',' << c.B << ',' << file << '\n';
        }
    }
    auto model = body->GetCollisionModel();
    if (!model)
        return;
    for (const auto& item : model->GetShapeInstances()) {
        std::string file;
        if (auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(item.shape)) {
            Row(name, index, 1, "box", box->GetLengths(), item.frame);
        } else if (auto cyl = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(item.shape)) {
            Row(name, index, 1, "cylinder", ChVector3d(cyl->GetRadius(), cyl->GetHeight(), 0), item.frame);
        } else if (auto ball = std::dynamic_pointer_cast<ChCollisionShapeSphere>(item.shape)) {
            Row(name, index, 1, "sphere", ChVector3d(ball->GetRadius(), 0, 0), item.frame);
        } else if (auto mesh = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(item.shape)) {
            Row(name, index, 1, "mesh", ChVector3d(mesh->GetRadius(), 0, 0), item.frame);
            file = DataName(std::dynamic_pointer_cast<ChTriangleMeshConnected>(mesh->GetMesh())->GetFileName());
        } else if (std::dynamic_pointer_cast<ChCollisionShapeConvexHull>(item.shape)) {
            Row(name, index, 1, "hull", VNULL, item.frame);
        } else {
            throw std::runtime_error("unknown collision shape");
        }
        std::cout << ",0,0,0,0," << file << '\n';
    }
    std::cout << name << ',' << index << ",2," << model->GetFamily() << ',' << model->GetFamilyMask() << ','
              << body->IsCollisionEnabled() << '\n';
}
CPP
cat > "$out/copter.cpp" <<'CPP'
#include "chrono_models/robot/copters/Little_Hexy.h"
#include "shapes.h"

int main() {
    SetChronoDataPath(CHRONO_DATA_DIR);
    ChSystemNSC sys;
    copter::Little_Hexy hexy(sys, ChVector3d(0, 0, 1));
    auto dump = [&](const std::string& name) {
        Dump(name, 0, hexy.GetChassis());
        for (int i = 0; i < 6; ++i)
            Dump(name, i + 1, hexy.GetProps()[i]);
    };
    hexy.AddVisualizationAssets();
    hexy.AddCollisionShapes(chrono_types::make_shared<ChContactMaterialNSC>());
    dump("hexy");
    // The base method with given frames adds a second set.
    hexy.Copter<6>::AddVisualizationAssets(GetChronoDataFile(hexy.GetChassisMeshFilename()),
                                           GetChronoDataFile(hexy.GetPropellerMeshFilename()),
                                           ChFrame<>(ChVector3d(0.1, 0.2, -0.3), QuatFromAngleX(0.25)),
                                           ChFrame<>(ChVector3d(0, 0, 0.05), QuatFromAngleZ(-0.5)));
    dump("hexy-frames");
}
CPP
cat > "$out/turtlebot.cpp" <<'CPP'
#include "chrono_models/robot/turtlebot/Turtlebot.h"
#include "shapes.h"

int main() {
    SetChronoDataPath(CHRONO_DATA_DIR);
    ChSystemNSC sys;
    turtlebot::TurtleBot robot(&sys, ChVector3d(0.125, -0.25, 0.375), QuatFromAngleZ(0.5));
    robot.Initialize();
    int i = 0;
    for (auto& body : sys.GetBodies())
        Dump("turtlebot", i++, body);
}
CPP
robot=$root/src/chrono_models/robot
program() {
    local name=$1
    shift
    "${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
        -DCHRONO_DATA_DIR="\"$root/data/\"" "$out/$name.cpp" "$@" \
        -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/$name"
}
program copter "$robot/copters/Little_Hexy.cpp"
program turtlebot "$robot/turtlebot/Turtlebot.cpp"
"$out/copter" > "$out/cpp.csv"
"$out/turtlebot" >> "$out/cpp.csv"
