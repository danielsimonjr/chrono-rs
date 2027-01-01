#!/usr/bin/env bash
# Usage: bash models-trucks.sh BUILD OUT [--legacy-duro-defaults] (shared Chrono_core and Chrono_vehicle)
# Use --legacy-duro-defaults to reproduce the committed Duro defaults and configuration rows from before #1074.
# Reads the truck wrapper classes Duro and U401 of chrono_models/vehicle, the roll stabilizer of Duro_Vehicle and the
# suspension queries of the Duro, U401, Kraz and MTV vehicle classes, and writes into OUT (headerless CSV, 17 significant digits):
#  - defaults.csv: the members of a wrapper as its constructor sets them, one row per wrapper: wrapper (0 Duro,
#    1 U401), contact method (0 NSC, 1 SMC), collision system (ChCollisionSystem::Type), chassis collision type,
#    chassis fixed, engine type, transmission type, brake locking, brake type, tire type, tire collision type,
#    tire step size [s], steering type, initial position xyz [m], rotation e0..e3, forward speed [m/s], the four
#    wheel speeds [rad/s], whether drag is applied (the enum values as compiled).
#  - configs.csv: one row per wrapper and option set after Initialize: wrapper, option set (see `configure`),
#    body count of the system, ChVehicle::GetMass [kg] after the
#    InitializeInertiaProperties of the wrapper, chassis reference position xyz [m], rotation e0..e3, chassis
#    forward speed [m/s], chassis fixed, 1 when a powertrain is installed, engine template (0 none, 1
#    EngineShafts, 2 EngineSimpleMap, 3 EngineSimple), transmission template (0 none, 1
#    AutomaticTransmissionShafts, 2 AutomaticTransmissionSimpleMap, 3 AutomaticTransmissionSimple), tire template
#    of every wheel (1 RigidTire, 2 TMeasyTire, 3 TMsimpleTire, 4 FialaTire), tire mass [kg] (GetTireMass), tire step size
#    [s], tire collision type, brake template of every wheel (1 BrakeSimple, 2 BrakeShafts), brake can lock,
#    contact method of the system, the four spindle speeds [rad/s], the number of chassis external loads.
#  - springs.csv: the vehicle classes Duro_Vehicle (0) and U401_Vehicle (1) with shaft brakes, Kraz_tractor (2) with
#    Kraz_trailer (3) and MTV_Vehicle with the walking beam and simple brakes (4), NSC, after Initialize at
#    (0, 0, 0.5), a roll of every chassis body (see `disturb`) and one ChSystem::Update, which evaluates the forces: vehicle (0 to 4), axle, side,
#    GetSpringLength [m], GetSpringDeformation [m], GetSpringForce [N], GetShockLength [m], GetShockVelocity [m/s],
#    GetShockForce [N]. The getters of Duro, U401 and MTV cast every axle to the class of the front axle, so their
#    rear axles are read through their own suspension classes (see `springs` and `truck_springs`).
#  - stabilizer.csv: the roll stabilizer of Duro_Vehicle::Initialize, the vehicle at (1, 2, 0.5) turned 0.3 rad
#    about Z: kind 0 for a body (index among the stabilizer bodies in system order, mass [kg], position xyz [m],
#    rotation e0..e3, inertia xx yy zz [kg.m2]), kind 1 for a joint (index among its joints in system order,
#    0 revolute 1 spherical, joint frame position xyz [m] on the second body, joint Z axis xyz, the
#    system indexes of its two bodies) (13 columns, zero padded).
# The program reads private members, so it is built with -fno-access-control; the model sources are compiled here.
set -euo pipefail
if [[ $# -gt 3 || ( $# -eq 3 && $3 != --legacy-duro-defaults ) ]]; then
    echo "Usage: $0 BUILD OUT [--legacy-duro-defaults]" >&2
    exit 2
fi
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-trucks.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <set>
#include <string>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDeDionAxle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChPushPipeAxle.h"
#include "chrono_models/vehicle/duro/Duro.h"
#include "chrono_models/vehicle/unimog/U401.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer.h"
#include "chrono_models/vehicle/mtv/MTV_Vehicle.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChSolidThreeLinkAxle.h"

using namespace chrono;
using namespace chrono::vehicle;

static FILE* file(const char* dir, const char* name) {
    return std::fopen((std::string(dir) + "/" + name).c_str(), "w");
}

static void p(FILE* f, double v) { std::fprintf(f, ",%.17g", v); }

static int code(const std::string& t) {
    for (auto [name, c] : {std::pair<const char*, int>{"EngineShafts", 1}, {"EngineSimpleMap", 2}, {"EngineSimple", 3},
                           {"AutomaticTransmissionShafts", 1}, {"AutomaticTransmissionSimpleMap", 2},
                           {"AutomaticTransmissionSimple", 3}, {"RigidTire", 1}, {"TMeasyTire", 2},
                           {"TMsimpleTire", 3}, {"FialaTire", 4}, {"BrakeSimple", 1}, {"BrakeShafts", 2}})
        if (t == name)
            return c;
    return -1;
}

template <typename W>
static void set_reference_powertrain(W& model, bool legacy) {
    if (legacy) {
        model.SetEngineType(EngineModelType::SIMPLE_MAP);
        model.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
    }
}

template <typename W>
static void defaults(FILE* f, int w, bool legacy = false) {
    W m;
    set_reference_powertrain(m, legacy);
    std::fprintf(f, "%d", w);
    for (double v : {(double)m.m_contactMethod, (double)m.m_collsysType, (double)m.m_chassisCollisionType,
                     (double)m.m_fixed, (double)m.m_engineType, (double)m.m_transmissionType, (double)m.m_brake_locking,
                     (double)m.m_brake_type, (double)m.m_tireType, (double)m.m_tire_collision_type,
                     m.m_tire_step_size, (double)m.m_steeringType})
        p(f, v);
    for (double v : {m.m_initPos.pos.x(), m.m_initPos.pos.y(), m.m_initPos.pos.z(), m.m_initPos.rot.e0(),
                     m.m_initPos.rot.e1(), m.m_initPos.rot.e2(), m.m_initPos.rot.e3(), m.m_initFwdVel})
        p(f, v);
    for (double v : m.m_initOmega)
        p(f, v);
    p(f, m.m_apply_drag);
    std::fprintf(f, "\n");
}

// Option set c of a wrapper; 0 keeps the defaults.
template <typename W>
static void configure(W& m, int c) {
    switch (c) {
        case 1: m.SetTireType(TireModelType::TMEASY); break;
        case 2: m.SetTireType(TireModelType::TMSIMPLE); break;
        case 3: m.SetTireType(TireModelType::FIALA); break;  // not handled: falls through to TMsimple
        case 4: m.SetTireType(TireModelType::RIGID_MESH); break;
        case 5: m.SetEngineType(EngineModelType::SHAFTS); m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SHAFTS); break;
        case 6: m.SetEngineType(EngineModelType::SHAFTS); m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP); break;
        case 7: m.SetEngineType(EngineModelType::SIMPLE); break;
        case 8: m.SetBrakeType(BrakeType::SHAFTS); break;
        case 9: m.SetChassisFixed(true); break;
        case 10:
            m.SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.8), QuatFromAngleZ(0.3)));
            m.SetInitFwdVel(2.5);
            m.SetInitWheelAngVel({1, 2, 3, 4});
            break;
        case 11:
            m.SetTireStepSize(1e-4);
            m.SetTireCollisionType(ChTire::CollisionType::FOUR_POINTS);
            m.EnableBrakeLocking(true);
            m.SetTireType(TireModelType::TMEASY);
            break;
        case 12: m.SetContactMethod(ChContactMethod::SMC); break;
        case 13: m.SetAerodynamicDrag(0.5, 5, 1.2); break;
        case 14: m.SetEngineType(EngineModelType::SIMPLE_MAP); m.SetTransmissionType(TransmissionModelType::MANUAL_SHAFTS); break;
        case 15: m.SetEngineType(EngineModelType::SIMPLE_MAP); m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SHAFTS); break;
        case 16: m.SetTireType(TireModelType::PAC02); break;  // not handled by either wrapper: falls through to TMsimple
    }
}
constexpr int CONFIGS = 17;

template <typename W>
static void configs(FILE* f, int w, bool legacy = false) {
    for (int c = 0; c < CONFIGS; c++) {
        W m;
        set_reference_powertrain(m, legacy);
        configure(m, c);
        m.Initialize();
        auto& v = m.GetVehicle();
        auto sys = m.GetSystem();
        std::fprintf(f, "%d,%d", w, c);
        p(f, sys->GetBodies().size());
        p(f, v.GetMass());
        const auto& ref = v.GetChassisBody()->GetFrameRefToAbs();
        for (double x : {ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                         ref.GetRot().e2(), ref.GetRot().e3()})
            p(f, x);
        p(f, v.GetChassis()->GetSpeed());
        p(f, v.GetChassisBody()->IsFixed());
        auto pt = v.GetPowertrainAssembly();
        p(f, pt ? 1 : 0);
        p(f, pt ? code(pt->GetEngine()->GetTemplateName()) : 0);
        p(f, pt ? code(pt->GetTransmission()->GetTemplateName()) : 0);
        std::shared_ptr<ChTire> first;
        for (auto& axle : v.GetAxles())
            for (auto& wheel : axle->GetWheels()) {
                p(f, code(wheel->GetTire()->GetTemplateName()));
                if (!first)
                    first = wheel->GetTire();
            }
        p(f, first->GetTireMass());
        p(f, first->m_stepsize);
        p(f, (int)first->m_collision_type);
        for (auto& axle : v.GetAxles())
            for (auto& brake : {axle->m_brake_left, axle->m_brake_right})
                p(f, code(brake->GetTemplateName()));
        p(f, v.GetAxle(0)->m_brake_left->m_can_lock);
        p(f, (int)sys->GetContactMethod());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                p(f, v.GetSpindleOmega(a, side));
        p(f, v.GetChassis()->m_external_loads.size());
        std::fprintf(f, "\n");
    }
}

// Rolls a chassis body 0.02 rad about the world X axis through its center of mass and gives it a roll rate of
// 0.3 rad/s about that axis, so that the left and right springs and shocks differ in length, velocity and force.
static void disturb(const std::shared_ptr<ChBody>& b) {
    b->SetRot(QuatFromAngleX(0.02) * b->GetRot());
    b->SetAngVelParent(ChVector3d(0.3, 0, 0));
}

// Axle 0 through the getters of the vehicle class; the getters cast every axle to the toe-bar class of axle 0
// (Duro_Vehicle.cpp:269-289, U401_Vehicle.cpp:135-158), so the rear axle is read through its own class R.
template <typename V, typename R>
static void springs(FILE* f, int variant) {
    V vehicle(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    disturb(vehicle.GetChassisBody());
    // The spring and shock forces are evaluated in an update of the system; without it they read 0.
    vehicle.GetSystem()->Update();
    auto rear = std::static_pointer_cast<R>(vehicle.GetAxle(1)->m_suspension);
    for (int a = 0; a < 2; a++)
        for (auto side : {LEFT, RIGHT}) {
            std::fprintf(f, "%d,%d,%d", variant, a, (int)side);
            if (a == 0)
                for (double x : {vehicle.GetSpringLength(a, side), vehicle.GetSpringDeformation(a, side),
                                 vehicle.GetSpringForce(a, side), vehicle.GetShockLength(a, side),
                                 vehicle.GetShockVelocity(a, side), vehicle.GetShockForce(a, side)})
                    p(f, x);
            else
                for (double x : {rear->GetSpringLength(side), rear->GetSpringDeformation(side), rear->GetSpringForce(side),
                                 rear->GetShockLength(side), rear->GetShockVelocity(side), rear->GetShockForce(side)})
                    p(f, x);
            std::fprintf(f, "\n");
        }
}

// One row of springs.csv through suspension class S.
template <typename S>
static void query(FILE* f, int variant, int a, std::shared_ptr<ChSuspension> susp) {
    auto s = std::static_pointer_cast<S>(susp);
    for (auto side : {LEFT, RIGHT}) {
        std::fprintf(f, "%d,%d,%d", variant, a, (int)side);
        for (double x : {s->GetSpringLength(side), s->GetSpringDeformation(side), s->GetSpringForce(side),
                         s->GetShockLength(side), s->GetShockVelocity(side), s->GetShockForce(side)})
            p(f, x);
        std::fprintf(f, "\n");
    }
}

// Kraz_tractor (variant 2) and the Kraz_trailer on it (variant 3) through the getters of their classes, and
// MTV_Vehicle with the walking beam (variant 4): front axle through the getters, the rear axles through
// ChSolidThreeLinkAxle (MTV_Vehicle.cpp:179-202 cast them to the toe-bar class).
static void truck_springs(FILE* f) {
    kraz::Kraz_tractor v(false, CollisionType::NONE, ChContactMethod::NSC);
    v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    kraz::Kraz_trailer t(v.GetSystem());
    t.Initialize(v.GetChassis());
    disturb(v.GetChassisBody());
    disturb(t.GetChassis()->GetBody());
    v.GetSystem()->Update();
    for (int a = 0; a < 3; a++)
        for (auto side : {LEFT, RIGHT}) {
            std::fprintf(f, "2,%d,%d", a, (int)side);
            for (double x : {v.GetSpringLength(a, side), v.GetSpringDeformation(a, side), v.GetSpringForce(a, side),
                             v.GetShockLength(a, side), v.GetShockVelocity(a, side), v.GetShockForce(a, side)})
                p(f, x);
            std::fprintf(f, "\n");
        }
    for (int a = 0; a < 3; a++)
        for (auto side : {LEFT, RIGHT}) {
            std::fprintf(f, "3,%d,%d", a, (int)side);
            for (double x : {t.GetSpringLength(a, side), t.GetSpringDeformation(a, side), t.GetSpringForce(a, side),
                             t.GetShockLength(a, side), t.GetShockVelocity(a, side), t.GetShockForce(a, side)})
                p(f, x);
            std::fprintf(f, "\n");
        }
    fmtv::MTV_Vehicle m(false, true, BrakeType::SIMPLE, ChContactMethod::NSC);
    m.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    disturb(m.GetChassisBody());
    disturb(m.GetChassisRearBody(0));
    m.GetSystem()->Update();
    for (auto side : {LEFT, RIGHT}) {
        std::fprintf(f, "4,0,%d", (int)side);
        for (double x : {m.GetSpringLength(0, side), m.GetSpringDeformation(0, side), m.GetSpringForce(0, side),
                         m.GetShockLength(0, side), m.GetShockVelocity(0, side), m.GetShockForce(0, side)})
            p(f, x);
        std::fprintf(f, "\n");
    }
    for (int a : {1, 2})
        query<ChSolidThreeLinkAxle>(f, 4, a, m.GetAxle(a)->m_suspension);
}

static void stabilizer(FILE* f) {
    duro::Duro_Vehicle vehicle(false, BrakeType::SHAFTS, SteeringTypeWV::PITMAN_ARM, ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.3)), 0);
    auto sys = vehicle.GetSystem();
    const std::set<std::string> bodies{"rockerL", "rockerR", "frontRodL", "frontRodR", "rearRodL", "rearRodR"};
    const auto& list = sys->GetBodies();
    auto index = [&](ChBodyFrame* b) {
        for (size_t i = 0; i < list.size(); i++)
            if (static_cast<ChBodyFrame*>(list[i].get()) == b)
                return (int)i;
        return -1;
    };
    int k = 0;
    for (auto& b : list) {
        if (!bodies.count(b->GetName()))
            continue;
        std::fprintf(f, "0,%d", k++);
        auto q = b->GetRot();
        auto j = b->GetInertiaXX();
        for (double x : {b->GetMass(), b->GetPos().x(), b->GetPos().y(), b->GetPos().z(), q.e0(), q.e1(), q.e2(),
                         q.e3(), j.x(), j.y(), j.z()})
            p(f, x);
        std::fprintf(f, "\n");
    }
    k = 0;
    for (auto& l : sys->GetLinks()) {
        std::string n = l->GetName();
        if (n.rfind("rockerPivot", 0) != 0 && n.rfind("sph", 0) != 0)
            continue;
        auto lock = std::dynamic_pointer_cast<ChLinkLock>(l);
        auto fr = lock->GetFrame2Abs();
        auto z = fr.GetRotMat().GetAxisZ();
        std::fprintf(f, "1,%d", k++);
        for (double x : {n.rfind("rocker", 0) == 0 ? 0. : 1., fr.GetPos().x(), fr.GetPos().y(), fr.GetPos().z(), z.x(),
                         z.y(), z.z(), (double)index(lock->GetBody1()), (double)index(lock->GetBody2()), 0., 0.})
            p(f, x);
        std::fprintf(f, "\n");
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[2]) + "/data/vehicle/");
    const bool legacy_duro_defaults = argc > 3;
    FILE* f = file(argv[1], "defaults.csv");
    defaults<duro::Duro>(f, 0, legacy_duro_defaults);
    defaults<unimog::U401>(f, 1);
    std::fclose(f);
    f = file(argv[1], "configs.csv");
    configs<duro::Duro>(f, 0, legacy_duro_defaults);
    configs<unimog::U401>(f, 1);
    std::fclose(f);
    f = file(argv[1], "springs.csv");
    springs<duro::Duro_Vehicle, ChDeDionAxle>(f, 0);
    springs<unimog::U401_Vehicle, ChPushPipeAxle>(f, 1);
    truck_springs(f);
    std::fclose(f);
    f = file(argv[1], "stabilizer.csv");
    stabilizer(f);
    std::fclose(f);
}
CPP
models="$root/src/chrono_models/vehicle"
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -DCH_API_COMPILE_MODELS -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    "$models"/duro/*.cpp "$models"/unimog/*.cpp "$models"/kraz/Kraz_t*.cpp "$models"/mtv/*.cpp "$models"/mtv/powertrain/*.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$out" "$root" "${@:3}" > /dev/null
