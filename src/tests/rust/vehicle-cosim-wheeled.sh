#!/usr/bin/env bash
# Usage: bash vehicle-cosim-wheeled.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The steps of ChVehicleCosimWheeledVehicleNode without MPI: the MBS node system (ChSystemSMC, ChSolverBB with 100
# iterations and tolerance 1e-10, linearized implicit Euler, gravity -9.81), the JSON HMMWV (HMMWV_Vehicle_4WD.json) built
# on that system with HMMWV_EngineShafts.json and HMMWV_AutomaticTransmissionShafts.json in a ChPowertrainAssembly,
# InitializeMBS at the location (0, 0, 0.55) above a terrain height of 0.1 m with a yaw of 0.3 rad, ApplyTireInfo with the
# node's DummyTire (copied here: it adds its mass and an inertia of 0.1 kg.m2 per axis and reports the cached spindle
# force), and per step of 1 ms: ApplySpindleForce, PreAdvance without a driver (throttle 0.5), DoStepDynamics and
# PostAdvance. Each tire gives mass 40 kg, radius 0.47 m and width 0.25 m. The spindle forces stand in for a terrain node,
# from the spindle state before the step (position p, velocity v, angular velocity w; terrain height h = 0.1):
#   depth = r - (p.z - h); no force when depth <= 0; else Fz = max(0, 2e5 depth - 4e3 v.z),
#   slip velocity s = v + w x (-r z), Fx = -0.8 Fz tanh(s.x / 0.2), Fy = -0.8 Fz tanh(s.y / 0.2),
#   force F = (Fx, Fy, Fz) at the point p, moment (-r z) x F.
# OUT/cosim.csv, headerless, 17 significant digits:
#   H, total mass before the tires (GetMass), spindle load (GetSpindleLoad, kg), then the mass and Iyy of each spindle
#      after ApplyTireInfo (front left, front right, rear left, rear right);
#   S, step, time after the step, chassis reference position xyz, rotation e0..e3, GetSpeed, then per spindle z, x
#      velocity and the spindle omega (GetSpindleOmega), then gear, engine motor speed, powertrain output torque.
#   Rows every 10 steps for 1500 steps.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-cosim-wheeled.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// ChVehicleCosimWheeledVehicleNode::DummyTire.
class DummyTire : public ChTire {
  public:
    DummyTire(int index, double mass, double radius, double width)
        : ChTire("dummy_tire"), m_index(index), m_mass(mass), m_radius(radius), m_width(width) {}
    virtual std::string GetTemplateName() const override { return "dummy_tire"; }
    virtual double GetRadius() const override { return m_radius; }
    virtual double GetWidth() const override { return m_width; }
    virtual double GetTireMass() const override { return m_mass; }
    virtual double GetAddedMass() const override { return m_mass; }
    virtual ChVector3d GetTireInertia() const override { return ChVector3d(0.1, 0.1, 0.1); }
    virtual ChVector3d GetAddedInertia() const override { return ChVector3d(0.1, 0.1, 0.1); }
    virtual TerrainForce ReportTireForce(ChTerrain* terrain) const override { return m_force; }
    virtual TerrainForce ReportTireForceLocal(ChTerrain* terrain, ChCoordsys<>& tire_frame) const override { return m_force; }
    virtual TerrainForce GetTireForce() const override { return m_force; }
    virtual void InitializeInertiaProperties() override {}
    virtual void UpdateInertiaProperties() override {}
    int m_index;
    double m_mass, m_radius, m_width;
    TerrainForce m_force;
};

static TerrainForce contact(const std::shared_ptr<ChBody>& s, double r, double h) {
    TerrainForce f;
    const ChVector3d p = s->GetPos(), v = s->GetPosDt(), w = s->GetAngVelParent();
    f.point = p;
    f.force = VNULL;
    f.moment = VNULL;
    const double depth = r - (p.z() - h);
    if (depth <= 0)
        return f;
    const double fz = std::max(0.0, 2e5 * depth - 4e3 * v.z());
    const ChVector3d arm(0, 0, -r);
    const ChVector3d slip = v + Vcross(w, arm);
    f.force = ChVector3d(-0.8 * fz * std::tanh(slip.x() / 0.2), -0.8 * fz * std::tanh(slip.y() / 0.2), fz);
    f.moment = Vcross(arm, f.force);
    return f;
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto solver = chrono_types::make_shared<ChSolverBB>();
    solver->SetMaxIterations(100);
    solver->SetTolerance(1e-10);
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetNumThreads(1);
    WheeledVehicle vehicle(&sys, GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"));
    auto engine = ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto transmission = ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    ChTerrain terrain;
    const double height = 0.1, radius = 0.47;
    // InitializeMBS
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.55) + ChVector3d(0, 0, height), QuatFromAngleZ(0.3)));
    vehicle.InitializePowertrain(powertrain);
    const double total = vehicle.GetMass();
    // ApplyTireInfo
    std::vector<std::shared_ptr<DummyTire>> tires;
    int index = 0;
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = chrono_types::make_shared<DummyTire>(index++, 40.0, radius, 0.25);
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
            tires.push_back(tire);
        }
    auto spindle = [&](int i) { return vehicle.GetWheel(i / 2, i % 2 == 0 ? LEFT : RIGHT)->GetSpindle(); };
    std::printf("H,%.17g,%.17g", total, total / 4);
    for (int i = 0; i < 4; i++)
        std::printf(",%.17g,%.17g", spindle(i)->GetMass(), spindle(i)->GetInertiaXX().y());
    std::printf("\n");
    const double step = 1e-3;
    for (int k = 1; k <= 1500; k++) {
        for (int i = 0; i < 4; i++)
            tires[i]->m_force = contact(spindle(i), radius, height);
        // PreAdvance without a driver.
        DriverInputs in;
        in.m_steering = 0;
        in.m_throttle = 0.5;
        in.m_braking = 0;
        vehicle.Synchronize(vehicle.GetChTime(), in, terrain);
        sys.DoStepDynamics(step);
        // PostAdvance: the vehicle does not own the system and does not step it.
        vehicle.Advance(step);
        if (k % 10)
            continue;
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        std::printf("S,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", k, sys.GetChTime(), ref.GetPos().x(),
                    ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(), ref.GetRot().e2(),
                    ref.GetRot().e3(), vehicle.GetSpeed());
        for (int i = 0; i < 4; i++)
            std::printf(",%.17g,%.17g,%.17g", spindle(i)->GetPos().z(), spindle(i)->GetPosDt().x(),
                        vehicle.GetSpindleOmega(i / 2, i % 2 == 0 ? LEFT : RIGHT));
        std::printf(",%d,%.17g,%.17g\n", transmission->GetCurrentGear(), engine->GetMotorSpeed(),
                    powertrain->GetOutputTorque());
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/cosim"
"$tmp/cosim" "$repo" | grep -v '^Loaded' > "$out/cosim.csv"
