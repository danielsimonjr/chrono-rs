#!/usr/bin/env bash
# Usage: bash models-car-wrappers.sh BUILD OUT
# The car wrapper classes sedan::Sedan, bmw::BMW_E90, artcar::ARTcar, gclass::G500, gator::Gator, citybus::CityBus and
# jeep::Cherokee of chrono_models/vehicle. Writes into OUT (headerless CSV, 17 significant digits):
#  - car-wrappers-defaults.csv: the members of a wrapper as its constructor sets them: wrapper, constructor (0 without
#    arguments, 1 with a ChSystem*), contact method, chassis collision type, chassis fixed, engine type, transmission
#    type, tire type, brake type, steering type, driveline type, brake locking, tire step size [s], initial position xyz
#    [m], rotation e0..e3, forward speed [m/s], the first four wheel speeds [rad/s], drag applied. Types are the option
#    names of the port; "-" where the wrapper has no such member.
#  - car-wrappers-choices.csv: one row per option set after Initialize: wrapper, the options tire, engine, transmission,
#    brake, driveline ("-" where the wrapper has no setter), then the class names (typeid) of the vehicle, the engine and
#    the transmission ("-" without a powertrain), the tire, the brake ("-" for an axle without one) of every axle and the
#    steering mechanisms, the tire mass of every axle [kg] and the driveline. The Gator leaves its wheels without tires
#    for the other tire types, and its Initialize then calls a null tire (Gator.cpp:162-168): no rows for them.
#  - car-wrappers-fixed.csv: one row per wrapper, those of the U401, the UAZBUS and UAZBUS_SAE, the Duro, the LMTV,
#    mrole_Full, the MTV and the tractor of the Kraz too, with SetChassisFixed(true) and TMeasy tires after one step of 1 ms from (1, 2, 0.6) m: chassis reference
#    position, GetSpeed [m/s].
# Without ChronoModels_vehicle in the build, the model sources are compiled here. The program reads private members, so
# it is built with -fno-access-control.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-car-wrappers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cxxabi.h>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <typeinfo>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_models/vehicle/artcar/ARTcar.h"
#include "chrono_models/vehicle/bmw/BMW_E90.h"
#include "chrono_models/vehicle/citybus/CityBus.h"
#include "chrono_models/vehicle/duro/Duro.h"
#include "chrono_models/vehicle/gator/Gator.h"
#include "chrono_models/vehicle/gclass/G500.h"
#include "chrono_models/vehicle/jeep/Cherokee.h"
#include "chrono_models/vehicle/kraz/Kraz.h"
#include "chrono_models/vehicle/mrole/mrole.h"
#include "chrono_models/vehicle/mtv/LMTV.h"
#include "chrono_models/vehicle/mtv/MTV.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_models/vehicle/uaz/UAZBUS.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAE.h"
#include "chrono_models/vehicle/unimog/U401.h"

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

static const std::vector<Named<DrivelineTypeWV>> DRIVES = {{DrivelineTypeWV::FWD, "fwd"},
                                                           {DrivelineTypeWV::RWD, "rwd"},
                                                           {DrivelineTypeWV::AWD, "awd"},
                                                           {DrivelineTypeWV::SIMPLE, "simple"}};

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
constexpr bool has_drive = requires(W& m) { m.SetDrivelineType(DrivelineTypeWV::SIMPLE); };

static void p(FILE* f, double v) { std::fprintf(f, ",%.17g", v); }

template <class W>
static void defaults(FILE* f, const char* wrapper, ChSystem* system) {
    std::unique_ptr<W> model(system ? new W(system) : new W());
    W& m = *model;
    std::string engine = "-", transmission = "-", brake = "-", steering = "-", drive = "-", locking = "-";
    ChContactMethod contact;
    CollisionType collision;
    TireModelType tire;
    if constexpr (requires { m.m_tireType; })
        contact = m.m_contactMethod, collision = m.m_chassisCollisionType, tire = m.m_tireType;
    else
        contact = m.m_contact_method, collision = m.m_chassis_collision_type, tire = m.m_tire_type;
    if constexpr (requires { m.m_engineType; }) {
        engine = name_of(ENGINES, m.m_engineType);
        transmission = name_of(TRANSMISSIONS, m.m_transmissionType);
    }
    if constexpr (requires { m.m_brake_type; })
        brake = name_of(BRAKES, m.m_brake_type);
    if constexpr (requires { m.m_steeringType; })
        steering = name_of(STEERINGS, m.m_steeringType);
    if constexpr (requires { m.m_driveline_type; })
        drive = name_of(DRIVES, m.m_driveline_type);
    if constexpr (requires { m.m_brake_locking; })
        locking = m.m_brake_locking ? "1" : "0";
    std::fprintf(f, "%s,%d,%s,%s,%d,%s,%s,%s,%s,%s,%s,%s", wrapper, system ? 1 : 0, contact == ChContactMethod::NSC ? "nsc" : "smc",
                 collision == CollisionType::NONE ? "none" : "other", (int)m.m_fixed, engine.c_str(), transmission.c_str(),
                 name_of(TIRES, tire), brake.c_str(), steering.c_str(), drive.c_str(), locking.c_str());
    p(f, m.m_tire_step_size);
    const auto& c = m.m_initPos;
    for (double v : {c.pos.x(), c.pos.y(), c.pos.z(), c.rot.e0(), c.rot.e1(), c.rot.e2(), c.rot.e3(), m.m_initFwdVel})
        p(f, v);
    for (int i = 0; i < 4; i++)
        p(f, m.m_initOmega[i]);
    p(f, m.m_apply_drag);
    std::fprintf(f, "\n");
}

struct Options {
    TireModelType tire = TireModelType::TMEASY;
    EngineModelType engine = EngineModelType::SIMPLE_MAP;
    TransmissionModelType transmission = TransmissionModelType::AUTOMATIC_SIMPLE_MAP;
    BrakeType brake = BrakeType::SIMPLE;
    DrivelineTypeWV drive = DrivelineTypeWV::SIMPLE;
};

template <class W>
static void choice(FILE* f, const char* wrapper, Options o) {
    W m;
    m.SetTireType(o.tire);
    if constexpr (has_powertrain<W>) {
        m.SetEngineType(o.engine);
        m.SetTransmissionType(o.transmission);
    }
    if constexpr (has_brake<W>)
        m.SetBrakeType(o.brake);
    if constexpr (has_drive<W>)
        m.SetDrivelineType(o.drive);
    m.Initialize();
    auto& v = m.GetVehicle();
    auto power = v.GetPowertrainAssembly();
    std::string tires, brakes, steerings, masses;
    auto add = [](std::string& list, const std::string& name) { list += (list.empty() ? "" : "|") + name; };
    for (auto& mechanism : v.m_steerings)
        add(steerings, cls(*mechanism));
    for (auto& axle : v.GetAxles()) {
        std::string name;
        char mass[32];
        for (auto& wheel : axle->GetWheels()) {
            if (!name.empty() && name != cls(*wheel->GetTire()))
                throw std::runtime_error("the tires of an axle differ");
            name = cls(*wheel->GetTire());
            std::snprintf(mass, sizeof mass, "%.17g", wheel->GetTire()->GetTireMass());
        }
        add(tires, name);
        add(masses, mass);
        add(brakes, axle->m_brake_left ? cls(*axle->m_brake_left) : "-");
    }
    std::fprintf(f, "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n", wrapper, name_of(TIRES, o.tire),
                 has_powertrain<W> ? name_of(ENGINES, o.engine) : "-",
                 has_powertrain<W> ? name_of(TRANSMISSIONS, o.transmission) : "-",
                 has_brake<W> ? name_of(BRAKES, o.brake) : "-", has_drive<W> ? name_of(DRIVES, o.drive) : "-",
                 cls(v).c_str(), power ? cls(*power->GetEngine()).c_str() : "-",
                 power ? cls(*power->GetTransmission()).c_str() : "-", tires.c_str(), brakes.c_str(), steerings.c_str(),
                 masses.c_str(), cls(*v.m_driveline).c_str());
}

template <class W>
static void choices(FILE* f, const char* wrapper) {
    const bool every_tire = !std::is_same_v<W, gator::Gator>;
    for (auto& t : TIRES)
        if (every_tire || t.value == TireModelType::RIGID || t.value == TireModelType::RIGID_MESH ||
            t.value == TireModelType::TMEASY)
            choice<W>(f, wrapper, {.tire = t.value});
    if constexpr (has_powertrain<W>)
        for (auto& e : ENGINES)
            for (auto& x : TRANSMISSIONS)
                choice<W>(f, wrapper, {.engine = e.value, .transmission = x.value});
    if constexpr (has_brake<W>)
        choice<W>(f, wrapper, {.brake = BrakeType::SHAFTS});
    if constexpr (has_drive<W>)
        for (auto& d : DRIVES)
            choice<W>(f, wrapper, {.drive = d.value});
}

template <class W>
static void fixed(FILE* f, const char* wrapper) {
    W m;
    constexpr bool kraz = std::is_same_v<W, kraz::Kraz>;
    if constexpr (!kraz)
        m.SetTireType(TireModelType::TMEASY);
    m.SetChassisFixed(true);
    m.SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.6), QUNIT));
    m.Initialize();
    RigidTerrain terrain(m.GetSystem());
    terrain.AddPatch(ChContactMaterial::DefaultMaterial(ChContactMethod::NSC), ChCoordsys<>(VNULL, QUNIT), 200, 200);
    terrain.Initialize();
    m.Synchronize(0, {0, 1, 0, 0}, terrain);
    m.Advance(1e-3);
    ChWheeledVehicle* vehicle;
    if constexpr (kraz)
        vehicle = &m.GetTractor();
    else
        vehicle = &m.GetVehicle();
    const auto& q = vehicle->GetChassis()->GetPos();
    std::fprintf(f, "%s", wrapper);
    for (double v : {q.x(), q.y(), q.z(), vehicle->GetSpeed()})
        p(f, v);
    std::fprintf(f, "\n");
}

template <class W>
static void all(FILE* d, FILE* c, FILE* x, const char* wrapper) {
    ChSystemNSC system;
    defaults<W>(d, wrapper, nullptr);
    defaults<W>(d, wrapper, &system);
    choices<W>(c, wrapper);
    fixed<W>(x, wrapper);
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/data/vehicle/");
    auto open = [&](const char* name) { return std::fopen((std::string(argv[1]) + "/" + name).c_str(), "w"); };
    FILE* d = open("car-wrappers-defaults.csv");
    FILE* c = open("car-wrappers-choices.csv");
    FILE* x = open("car-wrappers-fixed.csv");
    all<sedan::Sedan>(d, c, x, "Sedan");
    all<bmw::BMW_E90>(d, c, x, "BMW_E90");
    all<artcar::ARTcar>(d, c, x, "ARTcar");
    all<gclass::G500>(d, c, x, "G500");
    all<gator::Gator>(d, c, x, "Gator");
    all<citybus::CityBus>(d, c, x, "CityBus");
    all<jeep::Cherokee>(d, c, x, "Cherokee");
    fixed<unimog::U401>(x, "U401");
    fixed<uaz::UAZBUS>(x, "UAZBUS");
    fixed<uaz::UAZBUS_SAE>(x, "UAZBUS_SAE");
    fixed<duro::Duro>(x, "Duro");
    fixed<fmtv::LMTV>(x, "LMTV");
    fixed<mrole::mrole_Full>(x, "mrole_Full");
    fixed<fmtv::MTV>(x, "MTV");
    fixed<kraz::Kraz>(x, "Kraz");
    for (FILE* f : {d, c, x})
        std::fclose(f);
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++20 -O1 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -I"$here" -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
sources=("$tmp/main.cpp")
libraries=(-lChrono_vehicle -lChrono_core -ldl)
if [ -e "$build/lib/libChronoModels_vehicle.so" ]; then
    libraries=(-lChronoModels_vehicle "${libraries[@]}")
else
    flags+=(-DCH_API_COMPILE_MODELS)
    while IFS= read -r file; do sources+=("$file"); done < <(
        find "$models"/{sedan,bmw,artcar,gclass,gator,citybus,jeep,unimog,uaz,duro,mtv,mrole,kraz} -name '*.cpp' \
            ! -name '*AIDriver*' | sort)
fi
printf '%s\n' "${sources[@]}" |
    xargs -P 4 -I{} sh -c 'out=$1/$(basename "$2" .cpp).o; shift 2; exec "$@" -o "$out"' _ "$tmp" {} \
        "${CXX:-$compiler}" "${flags[@]}" -c {}
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/reference"
# Sedan_TMsimpleTire writes sedan.plt into the working directory.
(cd "$tmp" && ./reference "$out" "$root" > /dev/null)
