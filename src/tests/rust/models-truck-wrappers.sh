#!/usr/bin/env bash
# Usage: bash models-truck-wrappers.sh BUILD OUT [crash] (shared Chrono_core and Chrono_vehicle)
# The truck wrapper classes uaz::UAZBUS, uaz::UAZBUS_SAE, fmtv::LMTV, fmtv::MTV, mrole::mrole_Full, mrole::mrole_Reduced and
# kraz::Kraz of chrono_models/vehicle, compiled here. Writes into OUT (headerless CSV, 17 significant digits):
#  - defaults.csv: the members of a wrapper as its constructor sets them: wrapper, contact method, chassis collision
#    type, chassis fixed, engine type, transmission type, tire type, brake type, steering type, brake locking, tire
#    step size [s], initial position xyz [m], rotation e0..e3, forward speed [m/s], the first four wheel speeds
#    [rad/s], drag applied. Types are the option names of the port; "-" where the wrapper has no such member.
#  - choices.csv: one row per option set after Initialize: wrapper, the options tire, engine, transmission, brake,
#    steering, operation ("-" where the wrapper has no setter), then the class names (typeid) of the vehicle, the
#    engine and the transmission ("-" without a powertrain), the tire of every wheel, the brake of every axle and the
#    steering mechanisms, the tire mass [kg] and GetMaxTireSpeed [m/s] (0 where the wrapper has none).
#    The Kraz has no setter for a type; its row names the classes of the tractor. A type that
#    leaves the wheels of a wrapper without tires is left out: Initialize then calls a null tire. mrole_Reduced has no rows: mrole::Initialize
#    puts tires on the axles 2 and 3 (mrole.cpp:158, 202, 228, 254), which mrole_VehicleReduced does not have, and
#    crashes for every tire type (mrole_VehicleReduced.cpp:75 makes two axles). With the argument crash the program
#    only calls Initialize of mrole_Reduced with TMeasy tires, writes no table and ends with signal 11 (exit code 139).
#  - run.csv, states.csv: mrole_Reduced with TMeasy tires at (0, 0, 0.64) on a flat RigidTerrain patch (friction 0.9f).
#    The steps of mrole::Initialize are taken here one by one with tires on the two axles that the vehicle has: the
#    vehicle of CreateVehicle, mrole_EngineShafts with mrole_AutomaticTransmissionShafts, four mrole_TMeasyTire. The
#    Synchronize and Advance of the wrapper step it for 0.4 s in steps of 1 ms with 4096 iterations of the ChVehicle
#    solver (Barzilai-Borwein, 150 by default). mrole_Chassis adds its two contact boxes for CollisionType::NONE
#    as for PRIMITIVES (mrole_Chassis.cpp:97-98); they are removed here, as NONE, the default of the wrapper, asks.
#    The suspension yields under the 31.2 t chassis of the eight-wheeled vehicle, whose tail would else hit the ground
#    at 0.315 s. Driver inputs (time t in s): throttle 0 until 0.05 s, then
#    (t - 0.05) / 0.1 up to 1 and 0 after 0.3 s; steering 0.6 sin(4 pi (t - 0.1)) after 0.1 s; braking 0.8 after
#    0.32 s.
#    Three cases: 0 as above; 1 for 0.16 s with a forward speed of 20 m/s, a drag of 0.5 x 5 m^2 x 1.2 kg/m^3, the
#    differential of the axle 0 and the central one locked after the initialization; 2 for 0.16 s with a fixed chassis.
#    ChChassis::Synchronize only stores the drag; the load is evaluated in the next Update, after the step. The program
#    updates the load container after Synchronize, so that a step takes the drag of its own speed as in the port.
#    Without it the drag is one step late: 2.3e-8 m and 1.2e-6 m/s after 20 steps from 20 m/s.
#    One row every 20 steps and at step 0 (after Initialize, before the first Synchronize).
#    run.csv: case, step, time [s], chassis reference position xyz [m], rotation e0..e3, GetSpeed [m/s], spindle angular
#    speeds FL FR RL RR [rad/s], gear, engine motorshaft, transmission motorshaft and driveshaft speeds [rad/s],
#    powertrain output torque [N.m], vehicle mass [kg].
#    states.csv: for each case a first row "case,-1,nb,ns,nt", the masses of the moving bodies and the inertias of the
#    shafts in system order; then per row case, step, time, gear, time of the last shift, output torque, throttle of
#    the last Synchronize; per moving body COM position, rotation e0..e3, COM velocity and angular velocity in world axes; per shaft angle and
#    speed; per tire (axle order, left then right) the Dahl states brx, bry and the force and moment of the last
#    Advance in the contact frame; per brake GetBrakeTorque.
# The program reads private members, so it is built with -fno-access-control.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-truck-wrappers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cxxabi.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/chassis/ChRigidChassis.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono_models/vehicle/kraz/Kraz.h"
#include "chrono_models/vehicle/mrole/mrole.h"
#include "chrono_models/vehicle/mrole/mrole_TMeasyTire.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineShafts.h"
#include "chrono_models/vehicle/mtv/LMTV.h"
#include "chrono_models/vehicle/mtv/MTV.h"
#include "chrono_models/vehicle/uaz/UAZBUS.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAE.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class T>
struct Named {
    T value;
    const char* name;
};
static const std::vector<Named<TireModelType>> TIRES = {
    {TireModelType::RIGID, "rigid"},       {TireModelType::RIGID_MESH, "rigidMesh"},
    {TireModelType::FIALA, "fiala"},       {TireModelType::TMEASY, "tmeasy"},
    {TireModelType::TMSIMPLE, "tmsimple"}, {TireModelType::PAC89, "pac89"},
    {TireModelType::PAC02, "pac02"},       {TireModelType::ANCF, "ancf"},
    {TireModelType::ANCF_LUMPED, "ancfLumped"}, {TireModelType::REISSNER, "reissner"}};
static const std::vector<Named<EngineModelType>> ENGINES = {{EngineModelType::SHAFTS, "shafts"},
                                                            {EngineModelType::SIMPLE_MAP, "simpleMap"},
                                                            {EngineModelType::SIMPLE, "simple"}};
static const std::vector<Named<TransmissionModelType>> TRANSMISSIONS = {
    {TransmissionModelType::AUTOMATIC_SHAFTS, "automaticShafts"},
    {TransmissionModelType::AUTOMATIC_SIMPLE_MAP, "automaticSimpleMap"},
    {TransmissionModelType::AUTOMATIC_SIMPLE_CVT, "automaticSimpleCvt"},
    {TransmissionModelType::MANUAL_SHAFTS, "manualShafts"}};
static const std::vector<Named<BrakeType>> BRAKES = {{BrakeType::SIMPLE, "simple"}, {BrakeType::SHAFTS, "shafts"}};
static const std::vector<Named<SteeringTypeWV>> STEERINGS = {{SteeringTypeWV::PITMAN_ARM, "pitmanArm"},
                                                             {SteeringTypeWV::PITMAN_ARM_SHAFTS, "pitmanArmShafts"},
                                                             {SteeringTypeWV::RACK_PINION, "rackPinion"}};

template <class T>
static const char* name_of(const std::vector<Named<T>>& list, T value) {
    for (auto& e : list)
        if (e.value == value)
            return e.name;
    throw std::runtime_error("unknown option value");
}

// Class name of an object, without its namespaces.
template <class P>
static std::string cls(const P& part) {
    int status = 0;
    std::unique_ptr<char, void (*)(void*)> name(abi::__cxa_demangle(typeid(part).name(), nullptr, nullptr, &status),
                                               std::free);
    if (status != 0)
        throw std::runtime_error("demangle failed");
    std::string s = name.get();
    return s.substr(s.rfind(':') + 1);
}

template <class W>
constexpr bool has_brake = requires(W& m) { m.SetBrakeType(BrakeType::SIMPLE); };
template <class W>
constexpr bool has_powertrain = requires(W& m) { m.SetEngineType(EngineModelType::SHAFTS); };
template <class W>
constexpr bool has_steering = requires(W& m) { m.SetSteeringType(SteeringTypeWV::PITMAN_ARM); };
template <class W>
constexpr bool has_operation = requires(W& m) { m.SelectRoadOperation(); };

static void p(FILE* f, double v) { std::fprintf(f, ",%.17g", v); }

template <class W>
static void defaults(FILE* f, const char* wrapper) {
    W m;
    std::string brake = "-", steering = "-";
    TireModelType tire = TireModelType::TMEASY;
    bool drag = false;
    if constexpr (requires { m.m_tireType; })
        tire = m.m_tireType;
    if constexpr (requires { m.m_apply_drag; })
        drag = m.m_apply_drag;
    int locking = -1;
    if constexpr (requires { m.m_brake_type; })
        brake = name_of(BRAKES, m.m_brake_type);
    if constexpr (requires { m.m_steeringType; })
        steering = name_of(STEERINGS, m.m_steeringType);
    if constexpr (requires { m.m_brake_locking; })
        locking = m.m_brake_locking;
    std::fprintf(f, "%s,%s,%s,%d,%s,%s,%s,%s,%s,%s", wrapper, m.m_contactMethod == ChContactMethod::NSC ? "nsc" : "smc",
                 m.m_chassisCollisionType == CollisionType::NONE ? "none" : "other", (int)m.m_fixed,
                 name_of(ENGINES, m.m_engineType), name_of(TRANSMISSIONS, m.m_transmissionType),
                 name_of(TIRES, tire), brake.c_str(), steering.c_str(),
                 locking < 0 ? "-" : (locking ? "1" : "0"));
    p(f, m.m_tire_step_size);
    const auto& c = m.m_initPos;
    for (double v : {c.pos.x(), c.pos.y(), c.pos.z(), c.rot.e0(), c.rot.e1(), c.rot.e2(), c.rot.e3(), m.m_initFwdVel})
        p(f, v);
    for (int i = 0; i < 4; i++)
        p(f, m.m_initOmega[i]);
    p(f, drag);
    std::fprintf(f, "\n");
}

template <class W>
static void choice(FILE* f, const char* wrapper, TireModelType tire, EngineModelType engine,
                   TransmissionModelType transmission, BrakeType brake, SteeringTypeWV steering, int operation) {
    W m;
    constexpr bool kraz = std::is_same_v<W, kraz::Kraz>;
    if constexpr (!kraz)
        m.SetTireType(tire);
    if constexpr (has_powertrain<W>) {
        m.SetEngineType(engine);
        m.SetTransmissionType(transmission);
    }
    if constexpr (has_brake<W>)
        m.SetBrakeType(brake);
    if constexpr (has_steering<W>)
        m.SetSteeringType(steering);
    const char* names[] = {"road", "soil", "sand"};
    double speed = 0;
    if constexpr (has_operation<W>) {
        if (operation == 0)
            m.SelectRoadOperation();
        if (operation == 1)
            m.SelectOffroadSoilOperation();
        if (operation == 2)
            m.SelectOffroadSandOperation();
        speed = m.GetMaxTireSpeed();
    }
    m.Initialize();
    ChWheeledVehicle* vehicle;
    if constexpr (kraz)
        vehicle = &m.GetTractor();
    else
        vehicle = &m.GetVehicle();
    auto& v = *vehicle;
    auto power = v.GetPowertrainAssembly();
    std::string tire_class, brake_class, steering_class;
    for (auto& mechanism : v.m_steerings)
        steering_class += (steering_class.empty() ? "" : "|") + cls(*mechanism);
    double mass = 0;
    for (auto& axle : v.GetAxles()) {
        for (auto& wheel : axle->GetWheels()) {
            const auto name = cls(*wheel->GetTire());
            if (!tire_class.empty() && name != tire_class)
                throw std::runtime_error("the tires differ");
            tire_class = name;
            mass = wheel->GetTire()->GetTireMass();
        }
        brake_class += (brake_class.empty() ? "" : "|") + cls(*axle->m_brake_left);
    }
    std::fprintf(f, "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s", wrapper, name_of(TIRES, tire),
                 has_powertrain<W> ? name_of(ENGINES, engine) : "-",
                 has_powertrain<W> ? name_of(TRANSMISSIONS, transmission) : "-", has_brake<W> ? name_of(BRAKES, brake) : "-",
                 has_steering<W> ? name_of(STEERINGS, steering) : "-", has_operation<W> ? names[operation] : "-",
                 cls(v).c_str(), power ? cls(*power->GetEngine()).c_str() : "-",
                 power ? cls(*power->GetTransmission()).c_str() : "-", tire_class.c_str(), brake_class.c_str(),
                 steering_class.c_str());
    p(f, mass);
    p(f, speed);
    std::fprintf(f, "\n");
}

template <class W>
static void choices(FILE* f, const char* wrapper, bool every_tire) {
    const auto T = TireModelType::TMEASY;
    const auto E = EngineModelType::SHAFTS;
    const auto X = TransmissionModelType::AUTOMATIC_SHAFTS;
    const auto B = BrakeType::SIMPLE;
    const auto S = SteeringTypeWV::PITMAN_ARM;
    for (auto& t : TIRES)
        if (every_tire || t.value == TireModelType::RIGID || t.value == TireModelType::RIGID_MESH || t.value == T)
            choice<W>(f, wrapper, t.value, E, X, B, S, 0);
    if constexpr (has_powertrain<W>)
        for (auto& e : ENGINES)
            for (auto& x : TRANSMISSIONS)
                choice<W>(f, wrapper, T, e.value, x.value, B, S, 0);
    if constexpr (has_brake<W>)
        choice<W>(f, wrapper, T, E, X, BrakeType::SHAFTS, S, 0);
    if constexpr (has_steering<W>)
        for (auto& s : STEERINGS)
            choice<W>(f, wrapper, T, E, X, B, s.value, 0);
    if constexpr (has_operation<W>)
        for (int o : {1, 2})
            for (auto t : {TireModelType::RIGID, T})
                choice<W>(f, wrapper, t, E, X, B, S, o);
}

// Options of a replay case: 0 none; 1 forward speed, drag and locked differentials; 2 fixed chassis.
static void run(FILE* f, FILE* g, int option, int steps) {
    mrole::mrole_Reduced model;
    model.SetTireType(TireModelType::TMEASY);
    model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 0.64), QUNIT));
    if (option == 1) {
        model.SetInitFwdVel(20);
        model.SetAerodynamicDrag(0.5, 5, 1.2);
    }
    model.SetChassisFixed(option == 2);
    model.m_vehicle = model.CreateVehicle();
    model.m_vehicle->SetCollisionSystemType(model.m_collsysType);
    std::dynamic_pointer_cast<ChRigidChassis>(model.m_vehicle->GetChassis())->m_geometry.coll_boxes.clear();
    model.m_vehicle->SetInitWheelAngVel(model.m_initOmega);
    model.m_vehicle->Initialize(model.m_initPos, model.m_initFwdVel);
    if (model.m_apply_drag)
        model.m_vehicle->GetChassis()->SetAerodynamicDrag(model.m_Cd, model.m_area, model.m_air_density);
    model.m_vehicle->InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(
        chrono_types::make_shared<mrole::mrole_EngineShafts>("Engine"),
        chrono_types::make_shared<mrole::mrole_AutomaticTransmissionShafts>("Transmission")));
    for (auto& axle : model.m_vehicle->GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = chrono_types::make_shared<mrole::mrole_TMeasyTire>("Tire");
            model.m_vehicle->InitializeTire(tire, wheel, VisualizationType::NONE);
            tire->SetCollisionType(model.m_tire_collision_type);
        }
    model.m_vehicle->EnableBrakeLocking(model.m_brake_locking);
    model.m_vehicle->InitializeInertiaProperties();
    if (option == 1) {
        model.LockAxleDifferential(0, true);
        model.LockCentralDifferential(0, true);
    }
    auto& vehicle = model.GetVehicle();
    auto sys = model.GetSystem();
    sys->GetSolver()->AsIterative()->SetMaxIterations(4096);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    auto power = vehicle.GetPowertrainAssembly();
    auto engine = power->GetEngine();
    auto transmission = power->GetTransmission();
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed())
            bodies.push_back(b);
    const auto& shafts = sys->GetShafts();
    std::vector<std::shared_ptr<ChTMeasyTire>> tires;
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire()));
    std::fprintf(g, "%d,-1,%d,%d,%d", option, (int)bodies.size(), (int)shafts.size(), (int)tires.size());
    for (auto& b : bodies)
        p(g, b->GetMass());
    for (auto& s : shafts)
        p(g, s->GetInertia());
    std::fprintf(g, "\n");
    const double step = 1e-3;
    double shift_time = 0, throttle = 0;
    for (int i = 0; i <= steps; i++) {
        const double t = sys->GetChTime();
        if (i % 20 == 0) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            const auto& x = ref.GetPos();
            const auto& q = ref.GetRot();
            std::fprintf(f, "%d,%d", option, i);
            for (double v : {t, x.x(), x.y(), x.z(), q.e0(), q.e1(), q.e2(), q.e3(), vehicle.GetSpeed()})
                p(f, v);
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    p(f, vehicle.GetSpindleOmega(a, side));
            for (double v : {(double)transmission->GetCurrentGear(), engine->GetMotorSpeed(),
                             transmission->GetOutputMotorshaftSpeed(), vehicle.GetDriveline()->GetOutputDriveshaftSpeed(),
                             power->GetOutputTorque(), vehicle.GetMass()})
                p(f, v);
            std::fprintf(f, "\n");
            std::fprintf(g, "%d,%d", option, i);
            for (double v : {t, (double)transmission->GetCurrentGear(), shift_time, power->GetOutputTorque(), throttle})
                p(g, v);
            for (auto& b : bodies) {
                const auto &c = b->GetPos(), &v = b->GetPosDt();
                const auto& r = b->GetRot();
                const auto w = b->GetAngVelParent();
                for (double a : {c.x(), c.y(), c.z(), r.e0(), r.e1(), r.e2(), r.e3(), v.x(), v.y(), v.z(), w.x(), w.y(),
                                 w.z()})
                    p(g, a);
            }
            for (auto& s : shafts) {
                p(g, s->GetPos());
                p(g, s->GetPosDt());
            }
            for (auto& tire : tires) {
                ChVector2d dahl;
                tire->GetInternalStates(dahl);
                ChCoordsys<> frame;
                const auto w = tire->ReportTireForceLocal(&terrain, frame);
                for (double a : {dahl[0], dahl[1], w.force.x(), w.force.y(), w.force.z(), w.moment.x(), w.moment.y(),
                                 w.moment.z()})
                    p(g, a);
            }
            for (auto& axle : vehicle.GetAxles())
                for (auto& brake : {axle->m_brake_left, axle->m_brake_right})
                    p(g, brake->GetBrakeTorque());
            std::fprintf(g, "\n");
        }
        if (i == steps)
            break;
        DriverInputs in;
        in.m_throttle = t < 0.05 || t > 0.3 ? 0 : std::min(1.0, (t - 0.05) / 0.1);
        in.m_steering = t > 0.1 ? 0.6 * std::sin(2 * CH_2PI * (t - 0.1)) : 0;
        in.m_braking = t > 0.32 ? 0.8 : 0;
        in.m_clutch = 0;
        const int gear = transmission->GetCurrentGear();
        terrain.Synchronize(t);
        model.Synchronize(t, in, terrain);
        model.GetChassis()->m_container_external->Update(sys->GetChTime(), UpdateFlags::UPDATE_ALL);
        terrain.Advance(step);
        model.Advance(step);
        if (transmission->GetCurrentGear() != gear)
            shift_time = t;
        throttle = in.m_throttle;
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    const std::string out = argv[2];
    if (argc > 3 && std::string(argv[3]) == "crash") {
        mrole::mrole_Reduced model;
        model.SetTireType(TireModelType::TMEASY);
        std::fprintf(stderr, "mrole_Reduced::Initialize\n");
        model.Initialize();
        std::fprintf(stderr, "mrole_Reduced::Initialize returned\n");
        return 0;
    }
    auto open = [&](const char* name) { return std::fopen((out + "/" + name).c_str(), "w"); };
    FILE* f = open("defaults.csv");
    defaults<uaz::UAZBUS>(f, "UAZBUS");
    defaults<uaz::UAZBUS_SAE>(f, "UAZBUS_SAE");
    defaults<fmtv::LMTV>(f, "LMTV");
    defaults<fmtv::MTV>(f, "MTV");
    defaults<mrole::mrole_Full>(f, "mrole_Full");
    defaults<mrole::mrole_Reduced>(f, "mrole_Reduced");
    defaults<kraz::Kraz>(f, "Kraz");
    std::fclose(f);
    f = open("choices.csv");
    choices<uaz::UAZBUS>(f, "UAZBUS", true);
    choices<uaz::UAZBUS_SAE>(f, "UAZBUS_SAE", true);
    choices<fmtv::LMTV>(f, "LMTV", false);
    choices<fmtv::MTV>(f, "MTV", false);
    choices<mrole::mrole_Full>(f, "mrole_Full", false);
    choice<kraz::Kraz>(f, "Kraz", TireModelType::TMEASY, EngineModelType::SIMPLE_MAP,
                       TransmissionModelType::AUTOMATIC_SIMPLE_MAP, BrakeType::SIMPLE, SteeringTypeWV::PITMAN_ARM, 0);
    std::fclose(f);
    f = open("run.csv");
    FILE* g = open("states.csv");
    run(f, g, 0, 400);
    run(f, g, 1, 160);
    run(f, g, 2, 160);
    std::fclose(f);
    std::fclose(g);
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++20 -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
# One object per source, compiled at the same time.
find "$models/kraz" "$models/uaz" "$models/mtv" "$models/mrole" "$tmp/main.cpp" -name '*.cpp' -print0 |
    xargs -0 -P "$(nproc)" -I{} sh -c 'source=$1; objects=$2; shift 2
        exec "$@" -c "$source" -o "$objects/$(basename "$source" .cpp).o"' sh {} "$tmp" "${CXX:-$compiler}" "${flags[@]}"
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$root" "$out" ${3:+"$3"} > /dev/null
