#!/usr/bin/env bash
# Usage: bash src/tests/rust/tire-visual.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless OUT/visual.csv: the visualization assets that the JSON tire classes TMeasyTire,
# FialaTire, Pac89Tire, Pac02Tire, TMsimpleTire and RigidTire (data/vehicle/hmmwv/tire; the last with a cylinder,
# index 5, and with the contact mesh of HMMWV_RigidMeshTire_Coarse.json, index 6) and the JSON Wheel
# (data/vehicle/hmmwv/wheel/HMMWV_Wheel.json) put on their spindle. Each tire is mounted with the
# wheel on a spindle body, at a wheel offset of 0 and 0.1 m, on the left and the right side, and
# both parts take AddVisualizationAssets with PRIMITIVES, MESH and COLLISION (the mesh files are read).
# Record 0, one per tire after Initialize: 0, tire index, GetVisualizationWidth (GetWidth of a rigid tire), GetRadius [m].
# Record 1, one per tire, offset, side (0 left, 1 right) and visualization type (1 PRIMITIVES,
# 2 MESH, 3 COLLISION): 1, tire, offset, side, type, tire GetMeshFilename index (-1 empty, 0 left file,
# 1 right file), wheel GetMeshFilename index (-1 empty, 0 the rim file), shape count, then per
# shape of the spindle visual model: kind (0 cylinder, 1 triangle mesh), frame position (3) and
# quaternion (e0..e3), cylinder radius and height (0 for a mesh), then the shape count after the
# RemoveVisualizationAssets of the tire and of the wheel.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/visual.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>

#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/FialaTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/Pac89Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/RigidTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/TMsimpleTire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"

using namespace chrono;
using namespace chrono::vehicle;

static const char* FILES[] = {"TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire", "RigidTire", "RigidMeshTire_Coarse"};

static std::shared_ptr<ChTire> make(int i) {
    std::string f = GetVehicleDataFile(std::string("hmmwv/tire/HMMWV_") + FILES[i] + ".json");
    switch (i) {
        case 0:
            return chrono_types::make_shared<TMeasyTire>(f);
        case 1:
            return chrono_types::make_shared<FialaTire>(f);
        case 2:
            return chrono_types::make_shared<Pac89Tire>(f);
        case 3:
            return chrono_types::make_shared<Pac02Tire>(f);
        case 4:
            return chrono_types::make_shared<TMsimpleTire>(f);
        default:
            return chrono_types::make_shared<RigidTire>(f);
    }
}

static int mesh_index(const std::string& name, const std::string& left, const std::string& right) {
    if (name.empty())
        return -1;
    return name == left ? 0 : name == right ? 1 : 2;
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    SetChronoDataPath(std::string(argv[1]) + "/data/");
    std::cout << std::setprecision(17);
    for (int i = 0; i < 7; i++) {
        std::shared_ptr<ChTire> tire;
        for (double offset : {0.0, 0.1})
            for (int side = 0; side < 2; side++)
                for (auto vis : {VisualizationType::PRIMITIVES, VisualizationType::MESH, VisualizationType::COLLISION}) {
                    ChSystemNSC sys;
                    auto spindle = chrono_types::make_shared<ChSpindle>();
                    sys.AddBody(spindle);
                    auto wheel = chrono_types::make_shared<Wheel>(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
                    tire = make(i);
                    wheel->Initialize(nullptr, spindle, side == 0 ? LEFT : RIGHT, offset);
                    wheel->SetTire(tire);
                    tire->Initialize(wheel);
                    if (offset == 0 && side == 0 && vis == VisualizationType::PRIMITIVES)
                        std::cout << 0 << ',' << i << ','
                                  << (i < 5 ? std::dynamic_pointer_cast<ChForceElementTire>(tire)->GetVisualizationWidth()
                                            : tire->GetWidth())
                                  << ','
                                  << tire->GetRadius() << '\n';
                    wheel->AddVisualizationAssets(vis);
                    tire->AddVisualizationAssets(vis);
                    std::string left, right;
                    if (auto t = std::dynamic_pointer_cast<TMeasyTire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    if (auto t = std::dynamic_pointer_cast<FialaTire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    if (auto t = std::dynamic_pointer_cast<Pac89Tire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    if (auto t = std::dynamic_pointer_cast<Pac02Tire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    if (auto t = std::dynamic_pointer_cast<TMsimpleTire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    if (auto t = std::dynamic_pointer_cast<RigidTire>(tire)) {
                        left = t->m_meshFile_left;
                        right = t->m_meshFile_right;
                    }
                    std::cout << 1 << ',' << i << ',' << offset << ',' << side << ',' << int(vis) << ','
                              << mesh_index(tire->GetMeshFilename(), left, right) << ','
                              << mesh_index(wheel->GetMeshFilename(), wheel->m_vis_mesh_file, "");
                    auto model = spindle->GetVisualModel();
                    const auto& shapes = model->GetShapeInstances();
                    std::cout << ',' << shapes.size();
                    for (const auto& s : shapes) {
                        auto cyl = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                        const auto& fr = s.frame;
                        std::cout << ',' << (cyl ? 0 : 1);
                        for (int k = 0; k < 3; k++)
                            std::cout << ',' << fr.GetPos()[k];
                        for (int k = 0; k < 4; k++)
                            std::cout << ',' << fr.GetRot()[k];
                        std::cout << ',' << (cyl ? cyl->GetRadius() : 0) << ',' << (cyl ? cyl->GetHeight() : 0);
                    }
                    tire->RemoveVisualizationAssets();
                    wheel->RemoveVisualizationAssets();
                    std::cout << ',' << model->GetShapeInstances().size() << '\n';
                }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -fno-access-control -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$build" -isystem "$eigen" "$out/visual.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle \
    -lChrono_core -o "$out/visual"
"$out/visual" "$root" | grep -v "^Loaded JSON" > "$out/visual.csv"
