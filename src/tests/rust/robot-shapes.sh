#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-shapes.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv with the visual and collision shapes that the robot classes of src/chrono_models/robot put on their
# bodies. The first field names the robot and the case.
#   One row per shape, in body order and then in model order:
#     name, body index, layer (0 visual, 1 collision), kind (box, sphere, cylinder, polyline, mesh, hull), three dimensions,
#     frame position xyz, frame rotation wxyz, color flag, red, green, blue, mesh file relative to the data directory.
#     Dimensions: side lengths of a box; radius of a sphere; radius and height of a cylinder; sweep radius of a collision
#     mesh; the first point of a line, whose frame position is its last point; unused values are 0.
#   One row per body with a collision model: name, body index, 2, family, family mask, collision enabled.
#   One row per rover part: name, body index, 3, part name (GetName).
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
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/geometry/ChLineSegment.h"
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
// `turn` is a transform that the vertices of the mesh already have.
inline void Dump(const std::string& name, int index, const std::shared_ptr<ChBody>& body, const ChFrame<>* turn = nullptr) {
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
                Row(name, index, 0, "mesh", VNULL, turn ? *turn * item.frame : item.frame);
                file = DataName(mesh->GetMesh()->GetFileName());
            } else if (auto line = std::dynamic_pointer_cast<ChVisualShapeLine>(item.shape)) {
                auto segment = std::dynamic_pointer_cast<ChLineSegment>(line->GetLineGeometry());
                Row(name, index, 0, "polyline", segment->pA, ChFrame<>(segment->pB));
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
            Row(name, index, 1, "mesh", ChVector3d(mesh->GetRadius(), 0, 0), turn ? *turn * item.frame : item.frame);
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
cat > "$out/rovers.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#define private public
#define protected public
#include "chrono_models/robot/curiosity/Curiosity.h"
#include "chrono_models/robot/viper/Viper.h"
#undef private
#undef protected
#include "shapes.h"

template <class Part>
void DumpPart(const std::string& name, int& i, const std::shared_ptr<Part>& part) {
    if (part->GetName() + "_body" != part->GetBody()->GetName())
        throw std::runtime_error("body name");
    Dump(name, i++, part->GetBody(), &part->m_mesh_xform);
    std::cout << name << ',' << i - 1 << ",3," << part->GetName() << '\n';
}

// Cases: the default rover; the simple wheels with every part colliding and hidden wheels; the cylindrical wheels with only
// the wheels visible (Curiosity: with the scarecrow chassis).
void RunViper(int variant) {
    using namespace viper;
    ChSystemNSC sys;
    Viper rover(&sys, static_cast<ViperWheelType>(variant));
    rover.SetDriver(chrono_types::make_shared<ViperSpeedDriver>(0, 0));
    std::vector<std::shared_ptr<ViperPart>> parts = {rover.m_chassis};
    for (int w = 0; w < 4; ++w)
        parts.insert(parts.end(), {rover.m_wheels[w], rover.m_upper_arms[w], rover.m_lower_arms[w], rover.m_uprights[w]});
    if (variant == 1) {
        rover.SetWheelVisualization(false);
        for (auto& part : parts)
            part->EnableCollision(true);
        parts[1]->EnableCollision(false);
    }
    if (variant == 2) {
        rover.SetChassisVisualization(false);
        rover.SetSuspensionVisualization(false);
        parts[2]->SetVisualize(true);
        parts[2]->SetName("arm");
    }
    rover.Initialize(ChFrame<>());
    const std::string name = "viper-" + std::to_string(variant);
    int i = 0;
    for (auto& part : parts)
        DumpPart(name, i, part);
    for (size_t k = 17; k < sys.GetBodies().size(); ++k)
        Dump(name, int(k), sys.GetBodies()[k]);
}

void RunCuriosity(int variant) {
    using namespace curiosity;
    ChSystemNSC sys;
    Curiosity rover(&sys, variant == 2 ? CuriosityChassisType::Scarecrow : CuriosityChassisType::FullRover, static_cast<CuriosityWheelType>(variant));
    rover.SetDriver(chrono_types::make_shared<CuriositySpeedDriver>(0, 0));
    std::vector<std::shared_ptr<CuriosityPart>> parts = {rover.m_chassis, rover.m_diff_bar};
    for (int s = 0; s < 2; ++s)
        parts.insert(parts.end(), {rover.m_rockers[s], rover.m_bogies[s], rover.m_diff_links[s], rover.m_rocker_uprights[s], rover.m_bogie_uprights[s]});
    for (auto& wheel : rover.m_wheels)
        parts.push_back(wheel);
    if (variant == 1) {
        rover.SetWheelVisualization(false);
        for (auto& part : parts)
            part->EnableCollision(true);
        parts[12]->EnableCollision(false);
    }
    if (variant == 2) {
        rover.SetChassisVisualization(false);
        rover.SetSuspensionVisualization(false);
        parts[2]->SetVisualize(true);
        parts[2]->SetName("arm");
    }
    rover.Initialize(ChFrame<>());
    const std::string name = "curiosity-" + std::to_string(variant);
    int i = 0;
    for (auto& part : parts)
        DumpPart(name, i, part);
}

int main() {
    SetChronoDataPath(CHRONO_DATA_DIR);
    for (int variant = 0; variant < 3; ++variant) {
        RunViper(variant);
        RunCuriosity(variant);
    }
}
CPP
cat > "$out/robosimian.cpp" <<'CPP'
#include "chrono_models/robot/robosimian/RoboSimian.h"
#include "shapes.h"

using namespace chrono::robosimian;

// Cases: the defaults; meshes with every part colliding and a direct-drive wheel; a limb and the sled without shapes with the
// chassis and one limb colliding.
void Run(int variant) {
    ChSystemNSC sys;
    RoboSimian robot(&sys, true, false);
    robot.SetOutputDirectory(OUT_DIR, "shapes");
    std::shared_ptr<RS_WheelDD> wheel;
    robot.Initialize(ChCoordsys<>());
    if (variant == 1) {
        wheel = chrono_types::make_shared<RS_WheelDD>("dd", 2, robot.GetWheelDDContactMaterial(), &sys);
        wheel->Initialize(robot.GetChassisBody(), ChVector3d(-0.42943, -0.19252, 0.06380), ChVector3d(0.00000, +1.57080, -1.57080));
        robot.SetVisualizationTypeChassis(VisualizationType::MESH);
        robot.SetVisualizationTypeSled(VisualizationType::MESH);
        robot.SetVisualizationTypeLimbs(VisualizationType::MESH);
        wheel->SetVisualizationType(VisualizationType::COLLISION);
        robot.EnableCollision(CollisionFlags::ALL);
    }
    if (variant == 2) {
        robot.SetVisualizationTypeSled(VisualizationType::NONE);
        robot.SetVisualizationTypeLimb(RL, VisualizationType::NONE);
        robot.SetVisualizationTypeWheels(VisualizationType::MESH);
        robot.EnableCollision(CollisionFlags::CHASSIS);
        robot.GetLimb(RR)->SetCollideLinks(true);
        robot.GetLimb(FL)->SetCollideWheel(true);
    }
    for (size_t i = 0; i < sys.GetBodies().size(); ++i)
        Dump("robosimian-" + std::to_string(variant), int(i), sys.GetBodies()[i]);
}

int main() {
    SetChronoDataPath(CHRONO_DATA_DIR);
    for (int variant = 0; variant < 3; ++variant)
        Run(variant);
}
CPP
cat > "$out/industrial.cpp" <<'CPP'
#include "chrono_models/robot/industrial/IndustrialRobot6dof.h"
#include "chrono_models/robot/industrial/IndustrialRobotSCARA.h"
#include "shapes.h"

using namespace chrono::industrial;

// Cases: 0 the lines and volumes at the world frame, 1 the same on a tilted base with a color for all shapes afterwards.
template <class Robot, size_t N>
void Run(const std::string& name, const std::array<double, N>& lengths, int variant) {
    ChSystemNSC sys;
    Robot robot(&sys, lengths, variant ? ChFramed({0.125, -0.5, 1.25}, QuatFromAngleX(0.5) * QuatFromAngleY(-0.375)) : ChFramed());
    if (variant) {
        robot.Add3dShapes(0.0375, ChColor(0.25f, 0.5f, 0.75f));
        robot.Add1dShapes(ChColor(0.5f, 0.25f, 1.0f));
        robot.SetColor(ChColor(0.125f, 0.875f, 0.375f));
    } else {
        robot.Add1dShapes();
        robot.Add3dShapes(0.05);
    }
    for (size_t i = 0; i < sys.GetBodies().size(); ++i)
        Dump(name + "-" + std::to_string(variant), int(i), sys.GetBodies()[i]);
}

int main() {
    for (int variant = 0; variant < 2; ++variant) {
        Run<IndustrialRobot6dof, 4>("sixaxis", {0.18, 0.25, 0.317, 0.258}, variant);
        Run<IndustrialRobotSCARA, 5>("scara", {0.5, 0.375, 0.25, 0.125, 0.0625}, variant);
    }
}
CPP
robot=$root/src/chrono_models/robot
program() {
    local name=$1
    shift
    "${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$out" -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" \
        -DOUT_DIR="\"$out\"" -DCHRONO_DATA_DIR="\"$root/data/\"" "$out/$name.cpp" "$@" \
        -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/$name"
}
program copter "$robot/copters/Little_Hexy.cpp"
program turtlebot "$robot/turtlebot/Turtlebot.cpp"
program robosimian "$robot/robosimian/RoboSimian.cpp" "$robot/ChRobotActuation.cpp"
program rovers "$robot/viper/Viper.cpp" "$robot/curiosity/Curiosity.cpp"
program industrial "$robot"/industrial/IndustrialRobot{,6dof,SCARA}.cpp
"$out/copter" > "$out/cpp.csv"
"$out/turtlebot" >> "$out/cpp.csv"
"$out/rovers" >> "$out/cpp.csv"
"$out/robosimian" >> "$out/cpp.csv"
"$out/industrial" >> "$out/cpp.csv"
