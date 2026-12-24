#!/usr/bin/env bash
# Usage: bash suspension-rig-outputs.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The output side of the real ChSuspensionTestRigPlatform and ChSuspensionTestRigPushrod from the HMMWV front rig file
# (ride height 0.5 m) with the TMeasy tires and the data driver of demo_VEH_SuspensionTestRig, advanced 750 steps of
# 1 ms. Members that the rig keeps private are read with -fno-access-control.
# OUT/outputs.csv, headerless, 17 significant digits, the record kind and the rig (0 platform, 1 pushrod) first:
#   0, rig, left spindle xyz, right spindle xyz, tire radius at the start.
#   1, rig, body, on chassis, height, radius, frame position xyz, Z axis xyz of the frame, colour rgb: each cylinder that
#      the rig adds. Bodies: 0 left, 1 right.
#   2, rig, step, time after the step, driver started, rows collected so far, with SetPlotOutput(0.01).
#   3, rig, side, time, displacement input, GetActuatorDisp, GetActuatorForce, GetSpindlePos xyz, GetSpindleLinVel xyz,
#      GetWheelTravel, GetCamberAngle, force count, torque count, the suspension forces and torques: each row collected.
#   4, rig, side, line, the fields of that line of the file of PlotOutput as written.
#   5, rig, location xyz, post heights left and right before the last step (Advance sets the terrain from them), then GetProperties of the terrain of the rig: height, point xyz,
#      normal xyz, friction.
#   6, rig, part (0 chassis, 1 suspension, 2 steering, 3 brakes), index, output enabled after Initialize, when the rig
#      includes steering mechanism 0.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/suspension-rig-outputs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/core/ChDataPath.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRig.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h"

using namespace chrono;
using namespace chrono::vehicle;

static FILE* csv;
static void V(const ChVector3d& v) { std::fprintf(csv, ",%.17g,%.17g,%.17g", v.x(), v.y(), v.z()); }

static void Cylinders(int r, int body, bool chassis, ChBody& b, size_t from) {
    auto& shapes = b.GetVisualModel()->GetShapeInstances();
    for (size_t i = from; i < shapes.size(); i++) {
        auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(shapes[i].shape);
        const auto& f = shapes[i].frame;
        auto k = c->GetColor();
        std::fprintf(csv, "1,%d,%d,%d,%.17g,%.17g", r, chassis ? int(i - from) : body, chassis, c->GetHeight(), c->GetRadius());
        V(f.GetPos());
        V(f.GetRot().GetAxisZ());
        std::fprintf(csv, ",%.17g,%.17g,%.17g\n", k.R, k.G, k.B);
    }
}

int main(int argc, char** argv) {
    const std::string dir = argv[2];
    SetChronoDataPath(std::string(argv[1]) + "/data/");
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    csv = std::fopen((dir + "/outputs.csv").c_str(), "w");
    const std::string file = GetVehicleDataFile("hmmwv/suspensionTest/HMMWV_ST_front.json");
    for (int r = 0; r < 2; r++) {
        std::shared_ptr<ChSuspensionTestRig> rig;
        if (r == 0)
            rig = std::make_shared<ChSuspensionTestRigPlatform>(file);
        else
            rig = std::make_shared<ChSuspensionTestRigPushrod>(file);
        auto& vehicle = rig->GetVehicle();
        for (auto& wheel : vehicle.GetAxle(0)->GetWheels())
            vehicle.InitializeTire(ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json")), wheel,
                                   VisualizationType::NONE);
        rig->SetDriver(std::make_shared<ChSuspensionTestRigDataDriver>(GetVehicleDataFile("hmmwv/suspensionTest/ST_inputs.dat")));
        auto chassis = vehicle.GetChassisBody();
        size_t before = chassis->GetVisualModel() ? chassis->GetVisualModel()->GetShapeInstances().size() : 0;
        rig->Initialize();
        std::fprintf(csv, "0,%d", r);
        V(rig->GetSpindlePos(0, LEFT));
        V(rig->GetSpindlePos(0, RIGHT));
        std::fprintf(csv, ",%.17g\n", vehicle.GetAxle(0)->m_wheels[0]->GetTire()->GetRadius());
        auto platform = std::dynamic_pointer_cast<ChSuspensionTestRigPlatform>(rig);
        auto pushrod = std::dynamic_pointer_cast<ChSuspensionTestRigPushrod>(rig);
        if (platform) {
            Cylinders(r, 0, false, *platform->m_post_L[0], 0);
            Cylinders(r, 1, false, *platform->m_post_R[0], 0);
            Cylinders(r, 0, true, *chassis, before);
        } else {
            Cylinders(r, 0, false, *pushrod->m_rod_L[0], 0);
            Cylinders(r, 1, false, *pushrod->m_rod_R[0], 0);
        }
        std::fprintf(csv, "6,%d,0,0,%d\n", r, vehicle.GetChassis()->OutputEnabled());
        for (int a = 0; a < 2; a++) {
            std::fprintf(csv, "6,%d,1,%d,%d\n", r, a, vehicle.GetAxle(a)->m_suspension->OutputEnabled());
            std::fprintf(csv, "6,%d,3,%d,%d\n", r, a, vehicle.GetAxle(a)->m_brake_left->OutputEnabled());
        }
        std::fprintf(csv, "6,%d,2,0,%d\n", r, vehicle.GetSteering(0)->OutputEnabled());

        rig->SetPlotOutput(0.01);
        int rows = 0;
        double next = 0, post[2] = {0, 0};
        for (int s = 0; s < 750; s++) {
            if (platform)
                for (auto side : {LEFT, RIGHT})
                    post[side] = platform->CalcTerrainHeight(0, side);
            rig->Advance(1e-3);
            double time = vehicle.GetChTime();
            bool collected = rig->m_driver->Started() && rig->m_next_plot_output_time != next;
            next = rig->m_next_plot_output_time;
            rows += collected;
            if (s % 10 == 0 || collected || (time > 0.49 && time < 0.52))
                std::fprintf(csv, "2,%d,%d,%.17g,%d,%d\n", r, s, time, rig->m_driver->Started(), rows);
            if (!collected)
                continue;
            for (auto side : {LEFT, RIGHT}) {
                auto axle = vehicle.GetAxle(0);
                std::fprintf(csv, "3,%d,%d,%.17g,%.17g,%.17g,%.17g", r, (int)side, time,
                             side == LEFT ? rig->m_left_inputs[0] : rig->m_right_inputs[0], rig->GetActuatorDisp(0, side),
                             rig->GetActuatorForce(0, side));
                V(rig->GetSpindlePos(0, side));
                V(rig->GetSpindleLinVel(0, side));
                auto f = axle->m_suspension->ReportSuspensionForce(side);
                auto t = axle->m_suspension->ReportSuspensionTorque(side);
                std::fprintf(csv, ",%.17g,%.17g,%d,%d", rig->GetWheelTravel(0, side), axle->m_wheels[side]->GetTire()->GetCamberAngle(),
                             (int)f.size(), (int)t.size());
                for (auto& x : f)
                    std::fprintf(csv, ",%.17g", x.force);
                for (auto& x : t)
                    std::fprintf(csv, ",%.17g", x.torque);
                std::fprintf(csv, "\n");
            }
        }
        rig->PlotOutput(dir, "plot");
        for (int side = 0; side < 2; side++) {
            std::ifstream in(dir + "/plot_0_" + (side ? "R" : "L") + ".txt");
            std::string line;
            for (int n = 0; std::getline(in, line); n++) {
                line.pop_back();
                for (auto& c : line)
                    if (c == ' ') c = ',';
                std::fprintf(csv, "4,%d,%d,%d,%s\n", r, side, n, line.c_str());
            }
        }
        for (ChVector3d p : {ChVector3d(1.7, 0.9, 0.3), ChVector3d(1.7, -0.9, 0.3), ChVector3d(-3, 0, 1)}) {
            ChVector3d point, normal;
            double height;
            float mu;
            rig->m_terrain->GetProperties(p, point, height, normal, mu);
            std::fprintf(csv, "5,%d", r);
            V(p);
            std::fprintf(csv, ",%.17g,%.17g,%.17g", post[0], post[1], height);
            V(point);
            V(normal);
            std::fprintf(csv, ",%.17g\n", (double)mu);
        }
    }
    std::fclose(csv);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_vehicle -lChrono_core -o "$tmp/outputs"
"$tmp/outputs" "$repo" "$out" > "$out/log.out"
