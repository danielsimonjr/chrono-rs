#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmu-powertrain.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON. Compiles the C++ sources
# FMU_Powertrain.cpp and FMU_WheeledVehiclePtrain.cpp unchanged and calls their functions in
# the order of an FMI 2.0 master: exitInitializationModeIMPL, then for each DoStep the pre-step
# functions, doStepIMPL and the post-step functions. The fmu-forge library is only the
# interface around these calls; a declaration of the part that Chrono uses replaces it here.
#
# fmu-powertrain.csv, headerless, 17 significant digits, one row per DoStep:
#   scene, k, time, interval, step_size, throttle, clutch, driveshaft_speed,
#   driveshaft_torque, engine_reaction, transmission_reaction, gear, motor speed
#   scene 0: the files of data/vehicle/fmi/powertrain, the unit as compiled: ChEngineShafts and
#            ChAutomaticTransmissionShafts live in its ChSystem, which no function steps
#   scene 1: as scene 0, with one step of that system (SparseQR solver) after each Advance
#            of the assembly; these scenes keep the chassis that CreatePowertrain destroys
#   scene 2: as scene 1 with intervals of 2.4 ms (steps of 1, 1 and 0.4 ms)
#   scene 3: HMMWV_EngineSimpleMap and HMMWV_AutomaticTransmissionSimpleMap, as compiled
#   scene 4: HMMWV_EngineSimple and HMMWV_AutomaticTransmissionSimpleMap, as compiled,
#            intervals of 2.5 ms
#
# fmu-vehicle-ptrain.csv, headerless, 17 significant digits:
#   0, scene, step_size, init_loc xyz, init_yaw, g_acc xyz, then the outputs after initialization
#   1, scene, k, time, interval, steering, throttle, braking, clutch, then for the wheels FL, FR,
#     RL, RR the load (point, force, moment), then the outputs after the DoStep
#   outputs: ref_frame (pos, rot, pos_dt, rot_dt), then for each wheel pos, rot, lin_vel, ang_vel
#   scene 0: at the origin, SMC, 1 ms; scene 1: moved and turned, NSC, tilted gravity,
#            intervals of 2.5 ms
#   The joints are solved by SparseQR in place of the 150 Barzilai-Borwein iterations of the
#   vehicle system, which stop far from convergence.
set -euo pipefail
build=$(realpath "${1:?Provide a shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmu-powertrain.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp/fmi2"

cat >"$tmp/fmi2/FmuForgeExport.h" <<'CPP'
// The declarations of fmu-forge that src/chrono_fmi/fmi2/ChFmuForgeExport.h and the vehicle units use.
#pragma once
#include <deque>
#include <functional>
#include <list>
#include <map>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>
typedef const char* fmi2String;
typedef double fmi2Real;
typedef int fmi2Integer;
typedef int fmi2Boolean;
typedef unsigned int fmi2ValueReference;
enum fmi2Type { fmi2ModelExchange, fmi2CoSimulation };
enum fmi2Status { fmi2OK, fmi2Warning, fmi2Discard, fmi2Error, fmi2Fatal, fmi2Pending };
struct fmi2CallbackFunctions {};
namespace fmu_forge {
namespace fmi2 {
struct FmuVariable {
    enum class Type { Real, Integer, Boolean, String, Unknown };
    enum class CausalityType { parameter, calculatedParameter, input, output, local, independent };
    enum class VariabilityType { constant, fixed, tunable, discrete, continuous };
    enum class InitialType { none, exact, approx, calculated };
};
class FmuComponentBase {
  public:
    FmuComponentBase(fmi2String, fmi2Type, fmi2String, fmi2String resources, const fmi2CallbackFunctions*, fmi2Boolean, fmi2Boolean,
                     const std::unordered_map<std::string, bool>& = {}, const std::unordered_set<std::string>& = {}) : m_resources(resources) {}
    virtual ~FmuComponentBase() {}
    template <class T>
    void AddFmuVariable(T, const std::string&, FmuVariable::Type, const std::string& = "", const std::string& = "",
                        FmuVariable::CausalityType = FmuVariable::CausalityType::local,
                        FmuVariable::VariabilityType = FmuVariable::VariabilityType::continuous,
                        FmuVariable::InitialType = FmuVariable::InitialType::none) {}
    virtual fmi2Status doStepIMPL(fmi2Real, fmi2Real, fmi2Boolean) = 0;
    // One DoStep of the master.
    void DoStep(double time, double interval) {
        for (auto& f : m_pre) f();
        if (doStepIMPL(time, interval, 1) != fmi2OK) throw 1;
        for (auto& f : m_post) f();
    }
  protected:
    virtual fmi2Status enterInitializationModeIMPL() = 0;
    virtual fmi2Status exitInitializationModeIMPL() = 0;
    virtual void preModelDescriptionExport() {}
    virtual void postModelDescriptionExport() {}
    virtual bool is_cosimulation_available() const = 0;
    virtual bool is_modelexchange_available() const = 0;
    void initializeType(fmi2Type) {}
    void AddFmuUnit(...) {}
    void DeclareStateDerivative(const std::string&, const std::string&, const std::vector<std::string>&) {}
    void DeclareVariableDependencies(const std::string&, const std::vector<std::string>&) {}
    virtual void addDependencies(const std::string&, const std::vector<std::string>&) {}
    virtual void addDerivative(const std::string&, const std::string&, const std::vector<std::string>&) {}
    void AddPreStepFunction(std::function<void(void)> f) { m_pre.push_back(f); }
    void AddPostStepFunction(std::function<void(void)> f) { m_post.push_back(f); }
    std::string GetResourcesLocation() const { return m_resources; }
    std::string GetResourcePath(const std::string& f) const { return m_resources + f; }
    double GetTime() const { return m_time; }
    void sendToLog(std::string, fmi2Status, std::string) {}
    double m_time = 0;
  private:
    std::string m_resources;
    std::list<std::function<void(void)>> m_pre, m_post;
};
FmuComponentBase* fmi2InstantiateIMPL(fmi2String, fmi2Type, fmi2String, fmi2String, const fmi2CallbackFunctions*, fmi2Boolean, fmi2Boolean);
}  // namespace fmi2
}  // namespace fmu_forge
CPP

cat >"$tmp/powertrain.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>
#include <unordered_map>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "fmi2/FmuForgeExport.h"
#define private public
#include "FMU_Powertrain.h"
#undef private
#include "FMU_Powertrain.cpp"
struct Unit : FmuComponent {
    bool step_system;
    Unit(const char* res, bool s) : FmuComponent("powertrain", fmi2CoSimulation, "", res, nullptr, 0, 0), step_system(s) {}
    fmi2Status doStepIMPL(double t, double dt, int flag) override {
        if (!step_system) return FmuComponent::doStepIMPL(t, dt, flag);
        // The loop of doStepIMPL with a step of the system that holds the shafts.
        while (m_time < t + dt) {
            double h = std::min((t + dt - m_time), std::min(dt, step_size));
            powertrain->Advance(h);
            sys.DoStepDynamics(h);
            m_time += h;
        }
        return fmi2OK;
    }
    // CreatePowertrain destroys its chassis at its end (FMU_Powertrain.cpp:155), while the shafts keep pointers to
    // the body of the chassis: a step of the system would read freed memory. The stepped scenes keep the chassis.
    std::shared_ptr<Vehicle> vehicle;
    std::shared_ptr<Chassis> chassis;
    void Begin() {
        if (!step_system) { exitInitializationModeIMPL(); return; }
        engine = ReadEngineJSON(engine_JSON);
        transmission = ReadTransmissionJSON(transmission_JSON);
        powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
        vehicle = chrono_types::make_shared<Vehicle>(&sys);
        chassis = chrono_types::make_shared<Chassis>();
        chassis->Initialize(vehicle.get(), ChCoordsysd(), 0.0);
        chassis->SetFixed(true);
        powertrain->Initialize(chassis);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
    }
};
int main(int, char** argv) {
    std::string data = argv[1];
    for (int scene = 0; scene < 5; scene++) {
        std::string res = data + "fmi/powertrain/";
        Unit u(res.c_str(), scene == 1 || scene == 2);
        if (scene > 2) {
            u.engine_JSON = data + (scene == 3 ? "hmmwv/powertrain/HMMWV_EngineSimpleMap.json" : "hmmwv/powertrain/HMMWV_EngineSimple.json");
            u.transmission_JSON = data + "hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json";
        }
        u.Begin();
        double t = 0, dt = scene == 2 ? 2.4e-3 : scene == 4 ? 2.5e-3 : 1e-3;
        const int steps[] = {60, 1500, 600, 400, 400};
        for (int k = 0; k < steps[scene]; k++) {
            u.throttle = k < 300 || scene < 3 ? 0.5 + 0.5 * std::sin(8 * t) : 0;
            u.clutch = 0;
            // The drive shaft spins up through the shifts of the gearbox and slows down again.
            u.driveshaft_speed = scene < 3 ? 120 * std::sin(1.6 * t) : (scene == 4 ? -1 : 1) * 260 * std::sin(3 * t);
            u.DoStep(t, dt);
            printf("P%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%d,%.17g\n", scene, k, t, dt, u.step_size, u.throttle, u.clutch,
                   u.driveshaft_speed, u.driveshaft_torque, u.engine_reaction, u.transmission_reaction, u.transmission->GetCurrentGear(),
                   u.engine->GetMotorSpeed());
            t += dt;
        }
    }
}
CPP

cat >"$tmp/vehicle.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <memory>
#include <sstream>
#include <unordered_map>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "fmi2/FmuForgeExport.h"
#define private public
#include "FMU_WheeledVehiclePtrain.h"
#undef private
#include "FMU_WheeledVehiclePtrain.cpp"
struct Unit : FmuComponent {
    Unit(const char* res) : FmuComponent("vehicle", fmi2CoSimulation, "", res, nullptr, 0, 0) {}
    void Begin() { exitInitializationModeIMPL(); }
};
static void P(const ChVector3d& v) { printf(",%.17g,%.17g,%.17g", v.x(), v.y(), v.z()); }
static void Q(const ChQuaterniond& q) { printf(",%.17g,%.17g,%.17g,%.17g", q.e0(), q.e1(), q.e2(), q.e3()); }
static void Outputs(Unit& u) {
    P(u.ref_frame.GetPos()); Q(u.ref_frame.GetRot()); P(u.ref_frame.GetPosDt()); Q(u.ref_frame.GetRotDt());
    for (auto& w : u.wheel_data) { P(w.state.pos); Q(w.state.rot); P(w.state.lin_vel); P(w.state.ang_vel); }
    printf("\n");
}
int main(int, char** argv) {
    std::string res = std::string(argv[1]) + "fmi/wheeled_vehicle_ptrain/";
    for (int scene = 0; scene < 2; scene++) {
        Unit u(res.c_str());
        if (scene == 1) {
            u.init_loc = {3, -2, 0.7}; u.init_yaw = 0.6; u.system_SMC = 0; u.g_acc = {0.5, 0.2, -9.7};
        }
        u.Begin();
        // The joints are solved by a direct solver in place of the 150 iterations of the vehicle system.
        u.vehicle->GetSystem()->SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        printf("R0,%d,%.17g", scene, u.step_size); P(u.init_loc); printf(",%.17g", u.init_yaw); P(u.g_acc); Outputs(u);
        double t = 0, dt = scene ? 2.5e-3 : 1e-3;
        int steps = scene ? 16 : 40;
        double hold = u.vehicle->GetMass() * 9.8 / 4;
        for (int k = 0; k < steps; k++) {
            u.driver_inputs.m_steering = 0.6 * std::sin(40 * t);
            u.driver_inputs.m_throttle = 0.3 + 0.3 * std::sin(60 * t);
            u.driver_inputs.m_braking = t > 0.02 ? 0.4 : 0;
            u.driver_inputs.m_clutch = 0;
            printf("R1,%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", scene, k, t, dt, u.driver_inputs.m_steering, u.driver_inputs.m_throttle,
                   u.driver_inputs.m_braking, u.driver_inputs.m_clutch);
            for (int i = 0; i < 4; i++) {
                auto& w = u.wheel_data[i];
                w.load.point = w.wheel->GetPos() + ChVector3d(0.01 * i, 0.02, -0.4);
                w.load.force = ChVector3d(150 * std::sin(20 * t + i), 90 * std::cos(17 * t + i), hold * (1 + 0.1 * std::sin(25 * t + i)));
                w.load.moment = ChVector3d(5, 8 * std::sin(11 * t), -3);
                P(w.load.point); P(w.load.force); P(w.load.moment);
            }
            u.DoStep(t, dt);
            Outputs(u);
            t += dt;
        }
    }
}
CPP

for unit in powertrain:fmu2_powertrain vehicle:fmu2_wheeled_vehicle_ptrain; do
    name=${unit%%:*}
    "${CXX:-g++}" -std=c++17 -O2 -w -I"$tmp" -I"$root/src/chrono_vehicle/fmi/cosim/${unit##*:}" -I"$root/src" -I"$build/src" -I"$build" -I"$eigen" \
        -I"$root/src/chrono_thirdparty/rapidjson/include" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$root/src/chrono_thirdparty" \
        "$tmp/$name.cpp" -o "$tmp/$name" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core
done
"$tmp/powertrain" "$root/data/vehicle/" | sed -n 's/^P\([0-9]\)/\1/p' >"$out/fmu-powertrain.csv"
# Vehicle.json gives the steering frame as a quaternion of norm 1 + 2.5e-9, which the compiled frames use as it is and
# the port normalizes: the joints of the steering start open and the first step differs by 3.7e-5 rad/s. The unit reads
# a copy of the file with the same rotation at full precision.
mkdir -p "$tmp/data/fmi"
cp -r "$root/data/vehicle/fmi/wheeled_vehicle_ptrain" "$tmp/data/fmi/"
file="$tmp/data/fmi/wheeled_vehicle_ptrain/Vehicle.json"
grep -q '\[ 0.98699637, 0, 0.16074256, 0 \]' "$file"
sed -i 's/\[ 0.98699637, 0, 0.16074256, 0 \]/[ 0.9869963675381692, 0, 0.16074255959906542, 0 ]/' "$file"
"$tmp/vehicle" "$tmp/data/" | sed -n 's/^R\([01],\)/\1/p' >"$out/fmu-vehicle-ptrain.csv"
