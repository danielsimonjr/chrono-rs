#!/usr/bin/env bash
# Usage: bash src/tests/rust/wheel-rig-visuals.sh BUILD OUT (shared Chrono_vehicle)
# Four real ChWheelTestRig assemblies x NONE, PRIMITIVES, MESH, COLLISION.
# Fields: case, mode, kind (0 scene, 1 cylinder, 2 mesh, 3 coil, 4 segment),
# role (1 tire, 2 distance link, 0 otherwise), local center xyz, local Z in
# body axes, radius, length or resolution, turns or mesh ID (1 left, 2 coarse).
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat >reference.cpp <<'CPP'
#include <fstream>
#include <iomanip>
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChRigidTire.h"

using namespace chrono;
using namespace chrono::vehicle;
using Rig = ChWheelTestRig;

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::ofstream out(argv[2]);
    out << std::setprecision(17);
    const char* files[] = {"TMeasyTire", "RigidMeshTire_Coarse", "TMeasyTire", "TMsimpleTire"};
    const char* suspensions[] = {"", "", "HMMWV_DoubleWishboneFront", "HMMWV_ThreeLinkIRS"};
    const VisualizationType types[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH, VisualizationType::COLLISION};
    for (int k = 0; k < 4; k++) {
        for (int mode = 0; mode < 4; mode++) {
            ChSystemSMC sys;
            sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
            auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
            auto tire = ReadTireJSON(GetVehicleDataFile(std::string("hmmwv/tire/HMMWV_") + files[k] + ".json"));
            std::shared_ptr<Rig> rig;
            if (k < 2)
                rig = std::make_shared<Rig>(sys, wheel, tire);
            else {
                auto name = GetVehicleDataFile(std::string("hmmwv/suspension/") + suspensions[k] + ".json");
                rig = std::make_shared<Rig>(sys, wheel, tire, ReadSuspensionJSON(name));
            }
            rig->SetTerrainRigid(Rig::TerrainPatchSize(6, 4), Rig::TerrainParamsRigid());
            rig->SetNormalLoad(k < 2 ? 3500 : 9000);
            rig->SetVisualizationType(types[mode]);
            rig->Initialize(Rig::Mode::SUSPEND);
            rig->SetVisualizationType(VisualizationType::NONE);  // no retroactive changes
            out << k << ',' << mode << ",0,0,0,0,0,0,0,0,0,0,0\n";
            for (const auto& b : sys.GetBodies()) {
                auto model = b->GetVisualModel();
                const auto& name = b->GetName();
                if (!model || name.starts_with("patch_") || (name.starts_with("rig_") && b != wheel->GetSpindle()))
                    continue;
                const auto& shapes = model->GetShapeInstances();
                for (const auto& s : shapes) {
                    auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
                    auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape);
                    if (!c && !mesh)
                        throw std::runtime_error("unexpected body shape on " + name);
                    auto p = s.frame.GetPos();
                    auto z = s.frame.GetRot().GetAxisZ();
                    bool on_tire = b == wheel->GetSpindle() && &s == &shapes.back();
                    out << k << ',' << mode << ',' << (c ? 1 : 2) << ',' << on_tire << ',' << p.x() << ',' << p.y() << ',' << p.z()
                        << ',' << z.x() << ',' << z.y() << ',' << z.z();
                    if (c)
                        out << ',' << c->GetRadius() << ',' << c->GetHeight() << ",0\n";
                    else if (mesh->GetName() == "hmmwv_tire_left")
                        out << ",0,0,1\n";
                    else if (mesh->GetName() == "hmmwv_tire_coarse" ||
                             (k == 1 && mesh->GetMesh() == std::dynamic_pointer_cast<ChRigidTire>(tire)->GetContactMesh()))
                        out << ",0,0,2\n";
                    else
                        throw std::runtime_error("unexpected mesh " + mesh->GetName());
                }
            }
            for (const auto& l : sys.GetLinks()) {
                if (!l->GetVisualModel())
                    continue;
                for (const auto& s : l->GetVisualModel()->GetShapeInstances()) {
                    auto spring = std::dynamic_pointer_cast<ChVisualShapeSpring>(s.shape);
                    if (!spring && !std::dynamic_pointer_cast<ChVisualShapeSegment>(s.shape))
                        throw std::runtime_error("unexpected link shape");
                    auto role = std::dynamic_pointer_cast<ChLinkDistance>(l) ? 2 : 0;
                    out << k << ',' << mode << ',' << (spring ? 3 : 4) << ',' << role << ",0,0,0,0,0,0,"
                        << (spring ? spring->GetRadius() : 0) << ',' << (spring ? spring->GetResolution() : 0) << ',' << (spring ? spring->GetTurns() : 0) << '\n';
                }
            }
        }
    }
}
CPP
mkdir -p chrono_vehicle
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > chrono_vehicle/ChConfigVehicle.h
compiler=$(sed -n 's/^CMAKE_CXX_COMPILER:[^=]*=//p' "$build/CMakeCache.txt")
eigen=$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")
"${CXX:-$compiler}" -std=c++20 -DNDEBUG -I. -I"$build" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -isystem "${EIGEN3_INCLUDE_DIR:-$eigen}" reference.cpp -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o reference
./reference "$root/data" "$out/wheel-rig-visuals.csv"
awk -F, 'NF != 13 || /nan|inf/ { exit 1 } $3 == 0 { ++n } END { if (n != 16) exit 1 }' "$out/wheel-rig-visuals.csv"
