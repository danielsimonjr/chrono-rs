#!/usr/bin/env bash
# Usage: bash models-fleet-wrappers.sh BUILD OUT
# The wrapper classes of chrono_models/vehicle with two axles, MTV with three and mrole_Full with four, with TMeasy tires on
# a flat RigidTerrain patch (friction 0.9f), stepped by their own Synchronize and Advance in steps of 1 ms with the ChVehicle
# solver (Barzilai-Borwein) at 20000 iterations, which do not converge for the Cherokee: it runs with ChSolverPSOR,
# relaxation 1.95. The vehicle starts where its lowest tire touches the ground (rounded to
# 1 mm), at (1, 2) m turned by 0.3 rad about Z; the Sedan and the Gator are not turned.
# Each wrapper runs twice, both times with EnableBrakeLocking(true) where it has that function and hub brakes (the shaft
# brakes ignore it): with the options of its constructor and SetTireStepSize(2e-4), and with every option that it has
# among SetContactMethod(SMC), SetTireCollisionType(ENVELOPE), SetInitFwdVel(4), SetInitWheelAngVel(6, 6.5, 7, 7.5),
# SetAerodynamicDrag(0.5, 50, 1.2), the other brake type, LockAxleDifferential(-1) and LockCentralDifferential(0) after
# Initialize, and the simple-map powertrain where the default is the shaft one.
# Further runs with one of the two option sets give mrole every other SetDriveType, with shaft brakes for mrole_Reduced
# and SetRigidSteeringColumn(true) for mrole_Full, which changes nothing, and the MTV UseWalkingBeamRearSuspension(true).
# ARTcar runs again with SetMaxMotorVoltageRatio(0.6), SetStallTorque(0.8) and SetTireRollingResistance(0.02), and the
# Kraz with its trailer, whose axles, tires and brakes follow those of the tractor in every list; the mass and the number
# of axles of the row 0 are those of the tractor. It has no drag, brake type, locks or tire type to set.
# The Duro runs with the shaft powertrain, the only one that it has; its default leaves it without one.
# The last run is the U401 with every option and SetTireType(FIALA). A Fiala tire has no Dahl states: both are 0.
# mrole_Reduced goes through models-initialize.h, since its Initialize crashes.
# The arms of the Gator front suspension and the universal joints of the Sedan rear suspension get unit axes at a right
# angle (suspension-unit-axes.h). A run with a contact between bodies stops the program: the boxes that the Duro and
# mrole chassis add for CollisionType::NONE stay above the ground.
# Driver inputs (time t in s, the sum of the steps): throttle 0 until 0.05 s, then (t - 0.05) / 0.05 up to 1, 0 after
# 0.26 s; steering 0.6 sin(2 pi 5 (t - 0.155)) after 0.155 s; braking 1 after 0.275 s.
# OUT/fleet-wrappers.csv, headerless, 17 significant digits. Rows start with variant (the order of main) and kind:
#   0 (after Initialize): GetVehicle().GetMass(), tire mass, start height; number of moving bodies, of shafts, of tires,
#     of steering actuators and of axles; the mass of each body (GetBodies order), the inertia of each shaft (GetShafts);
#   1 (before the Synchronize of a step that starts a window) and 2 (20 steps later): step, time, time of the last
#     Synchronize, throttle of the last Synchronize; gear, time since the last shift of a shaft transmission (0 for
#     another one), powertrain GetOutputTorque, engine GetMotorSpeed and GetOutputMotorshaftTorque, transmission
#     GetOutputMotorshaftSpeed and GetOutputDriveshaftTorque (all 0 without a powertrain), driveline
#     GetOutputDriveshaftSpeed; the drag of the last Synchronize along the X axis of the chassis COM frame [N], which
#     the next step applies (ChChassis::Synchronize sets it, the update at the end of a step evaluates it); per
#     steering actuator the value and derivative of its function (ChFunctionSetpoint of a motor, ChFunctionConst of a
#     rack); per body COM position, rotation e0..e3, COM velocity and angular velocity in
#     world axes; per shaft angle and speed; per tire (GetAxles, GetWheels order) the Dahl states and the force and
#     moment of the last Advance in the contact frame; per brake GetBrakeTorque over the largest torque of its class.
# OUT/fleet-wrappers-names.txt lists the body and shaft names.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-fleet-wrappers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "models-initialize.h"
#include "suspension-unit-axes.h"

#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkLockLinActuator.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChShaftsMotorPosition.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeShafts.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.h"
#include "chrono_models/vehicle/artcar/ARTcar.h"
#include "chrono_models/vehicle/bmw/BMW_E90.h"
#include "chrono_models/vehicle/citybus/CityBus.h"
#include "chrono_models/vehicle/duro/Duro.h"
#include "chrono_models/vehicle/gator/Gator.h"
#include "chrono_models/vehicle/gclass/G500.h"
#include "chrono_models/vehicle/jeep/Cherokee.h"
#include "chrono_models/vehicle/kraz/Kraz.h"
#include "chrono_models/vehicle/mtv/LMTV.h"
#include "chrono_models/vehicle/mtv/MTV.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_models/vehicle/uaz/UAZBUS.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAE.h"
#include "chrono_models/vehicle/unimog/U401.h"

struct Output {
    FILE* csv;
    FILE* names;
};

static const int WINDOWS[] = {0, 45, 150, 270};

static double max_torque(ChBrake& b) {
    if (auto* s = dynamic_cast<ChBrakeSimple*>(&b))
        return s->GetMaxBrakingTorque();
    if (auto* s = dynamic_cast<ChBrakeShafts*>(&b))
        return s->GetMaxBrakingTorque();
    throw std::runtime_error("brake class");
}

// The options of one run beside those that every wrapper has.
template <class M>
using More = std::function<void(M&)>;

template <class M>
static ChWheeledVehicle& wheeled(M& m) {
    if constexpr (std::is_same_v<M, kraz::Kraz>)
        return m.GetTractor();
    else
        return m.GetVehicle();
}

// The axles of the vehicle, for the Kraz then those of its trailer, each with its chassis.
template <class M>
static std::vector<std::pair<std::shared_ptr<ChAxle>, ChChassis*>> all_axles(M& m) {
    std::vector<std::pair<std::shared_ptr<ChAxle>, ChChassis*>> out;
    for (auto& axle : wheeled(m).GetAxles())
        out.push_back({axle, wheeled(m).GetChassis().get()});
    if constexpr (std::is_same_v<M, kraz::Kraz>)
        for (auto& axle : m.GetTrailer().GetAxles())
            out.push_back({axle, m.GetTrailer().GetChassis().get()});
    return out;
}

template <class M>
static std::unique_ptr<M> build(bool options, const More<M>& more, double z) {
    // The unit axes of suspension-unit-axes.h are given in world axes.
    constexpr bool straight = std::is_same_v<M, sedan::Sedan> || std::is_same_v<M, gator::Gator>;
    auto m = std::make_unique<M>();
    if constexpr (requires { m->SetTireType(TireModelType::TMEASY); })
        m->SetTireType(TireModelType::TMEASY);
    m->SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, z), QuatFromAngleZ(straight ? 0 : 0.3)));
    if constexpr (std::is_same_v<M, duro::Duro>) {
        m->SetEngineType(EngineModelType::SHAFTS);
        m->SetTransmissionType(TransmissionModelType::AUTOMATIC_SHAFTS);
    }
    if (!options)
        m->SetTireStepSize(2e-4);
    if (options) {
        m->SetContactMethod(ChContactMethod::SMC);
        m->SetInitFwdVel(4);
        m->SetInitWheelAngVel({6, 6.5, 7, 7.5});
        // MTV_Vehicle::Initialize reads six values.
        if constexpr (std::is_same_v<M, fmtv::MTV>)
            m->SetInitWheelAngVel({6, 6.5, 7, 7.5, 8, 8.5});
        if constexpr (requires { m->SetAerodynamicDrag(0.5, 50, 1.2); })
            m->SetAerodynamicDrag(0.5, 50, 1.2);
        if constexpr (requires { m->SetTireCollisionType(ChTire::CollisionType::ENVELOPE); })
            m->SetTireCollisionType(ChTire::CollisionType::ENVELOPE);
        if constexpr (requires { m->SetBrakeType(BrakeType::SIMPLE); })
            if constexpr (!std::is_same_v<M, mrole::mrole_Reduced>)
                m->SetBrakeType(m->m_brake_type == BrakeType::SIMPLE ? BrakeType::SHAFTS : BrakeType::SIMPLE);
        if constexpr (std::is_base_of_v<mrole::mrole, M> || std::is_same_v<M, fmtv::LMTV> ||
                      std::is_same_v<M, fmtv::MTV>) {
            m->SetEngineType(EngineModelType::SIMPLE_MAP);
            m->SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
        }
    }
    if (more)
        more(*m);
    // ChBrakeShafts ignores the flag.
    if constexpr (requires { m->EnableBrakeLocking(true); })
        if (m->m_brake_type == BrakeType::SIMPLE)
            m->EnableBrakeLocking(true);
    initialize(*m);
    if (options) {
        if constexpr (requires { m->LockAxleDifferential(-1, true); })
            m->LockAxleDifferential(-1, true);
        if constexpr (requires { m->LockCentralDifferential(0, true); })
            m->LockCentralDifferential(0, true);
    }
    return m;
}

template <class M>
static void run(Output o, int variant, bool options, const More<M>& more) {
    double z = 0;
    {
        auto m = build<M>(options, more, 1);
        double low = std::numeric_limits<double>::infinity();
        for (auto& [axle, chassis] : all_axles(*m))
            for (auto& wheel : axle->GetWheels())
                low = std::min(low, wheel->GetSpindle()->GetPos().z() - wheel->GetTire()->GetRadius());
        z = std::round((1 - low) * 1000) / 1000;
    }
    auto m = build<M>(options, more, z);
    auto& v = wheeled(*m);
    const auto axles = all_axles(*m);
    auto* sys = v.GetSystem();
    for (auto& [axle, chassis] : axles) {
        const auto frame = ChVector3d(1, 2, z) + axle->m_suspension->GetRelPosition();
        unit_arms(*axle->m_suspension, *chassis, frame);
        unit_universals(*axle->m_suspension, *chassis, frame);
    }
    if (std::is_same<M, jeep::Cherokee>::value) {
        auto solver = chrono_types::make_shared<ChSolverPSOR>();
        solver->SetOmega(1.95);
        solver->SetTolerance(0);
        sys->SetSolver(solver);
    }
    sys->GetSolver()->AsIterative()->SetMaxIterations(20000);
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed())
            bodies.push_back(b);
    RigidTerrain terrain(sys);
    auto mat = ChContactMaterial::DefaultMaterial(sys->GetContactMethod());
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();
    std::vector<std::shared_ptr<ChFunction>> steering;
    for (auto& link : sys->GetLinks()) {
        if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link))
            steering.push_back(motor->GetAngleFunction());
        if (auto rack = std::dynamic_pointer_cast<ChLinkLockLinActuator>(link))
            steering.push_back(rack->GetActuatorFunction());
    }
    for (auto& item : sys->GetOtherPhysicsItems())
        if (auto motor = std::dynamic_pointer_cast<ChShaftsMotorPosition>(item))
            steering.push_back(motor->GetPositionFunction());
    std::vector<std::shared_ptr<ChForceElementTire>> tires;
    for (auto& [axle, chassis] : axles)
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChForceElementTire>(wheel->GetTire()));
    const auto& shafts = sys->GetShafts();
    auto put = [&](double x) { std::fprintf(o.csv, ",%.17g", x); };
    auto put3 = [&](const ChVector3d& x) { put(x.x()), put(x.y()), put(x.z()); };
    std::fprintf(o.csv, "%d,0", variant);
    put(v.GetMass());
    put(tires[0]->GetTireMass());
    put(z);
    std::fprintf(o.csv, ",%zu,%zu,%zu,%zu,%d", bodies.size(), shafts.size(), tires.size(), steering.size(),
                 (int)v.GetNumberAxles());
    for (auto& b : bodies) {
        put(b->GetMass());
        std::fprintf(o.names, "%d body %s\n", variant, b->GetName().c_str());
    }
    for (auto& s : shafts) {
        put(s->GetInertia());
        std::fprintf(o.names, "%d shaft %s %g\n", variant, s->GetName().c_str(), s->GetInertia());
    }
    std::fprintf(o.csv, "\n");
    auto power = v.GetPowertrainAssembly();
    auto automatic = std::dynamic_pointer_cast<ChAutomaticTransmissionShafts>(power ? power->GetTransmission() : nullptr);
    double last = 0;
    DriverInputs in = {0, 0, 0, 0};
    auto state = [&](int kind, int step, double t) {
        std::fprintf(o.csv, "%d,%d,%d", variant, kind, step);
        put(t);
        put(last);
        put(in.m_throttle);
        std::fprintf(o.csv, ",%d", power ? power->GetTransmission()->GetCurrentGear() : 0);
        put(automatic ? t - automatic->m_last_time_gearshift : 0);
        put(power ? power->GetOutputTorque() : 0);
        put(power ? power->GetEngine()->GetMotorSpeed() : 0);
        put(power ? power->GetEngine()->GetOutputMotorshaftTorque() : 0);
        put(power ? power->GetTransmission()->GetOutputMotorshaftSpeed() : 0);
        put(power ? power->GetTransmission()->GetOutputDriveshaftTorque() : 0);
        put(v.GetDriveline()->GetOutputDriveshaftSpeed());
        auto& loads = v.GetChassis()->m_container_external->GetLoadList();
        put(loads.empty() ? 0 : std::static_pointer_cast<ChLoadBodyForce>(loads[0])->m_force.x());
        for (auto& f : steering) {
            put(f->GetVal(t));
            put(f->GetDer(t));
        }
        for (auto& b : bodies) {
            put3(b->GetPos());
            for (double q : {b->GetRot().e0(), b->GetRot().e1(), b->GetRot().e2(), b->GetRot().e3()})
                put(q);
            put3(b->GetPosDt());
            put3(b->GetAngVelParent());
        }
        for (auto& s : shafts) {
            put(s->GetPos());
            put(s->GetPosDt());
        }
        for (auto& tire : tires) {
            ChVector2d dahl(0, 0);
            tire->GetInternalStates(dahl);
            ChCoordsys<> frame;
            const auto f = tire->ReportTireForceLocal(&terrain, frame);
            put(dahl[0]);
            put(dahl[1]);
            put3(f.force);
            put3(f.moment);
        }
        for (auto& [axle, chassis] : axles)
            for (auto& b : {axle->m_brake_left, axle->m_brake_right})
                put(b ? b->GetBrakeTorque() / max_torque(*b) : 0);
        std::fprintf(o.csv, "\n");
    };
    for (int i = 0;; i++) {
        const double t = sys->GetChTime();
        for (int w : WINDOWS)
            if (i == w + 20)
                state(2, i, t);
        if (i == std::end(WINDOWS)[-1] + 20)
            break;
        for (int w : WINDOWS)
            if (i == w)
                state(1, i, t);
        in.m_throttle = t < 0.05 || t > 0.26 ? 0 : std::min(1.0, (t - 0.05) / 0.05);
        in.m_steering = t > 0.155 ? 0.6 * std::sin(CH_2PI * 5 * (t - 0.155)) : 0;
        in.m_braking = t < 0.275 ? 0 : 1;
        terrain.Synchronize(t);
        m->Synchronize(t, in, terrain);
        terrain.Advance(1e-3);
        m->Advance(1e-3);
        last = t;
        if (sys->GetNumContacts() > 0)
            throw std::runtime_error("contact in variant " + std::to_string(variant));
    }
}

int main(int, char** argv) {
    const std::string out = argv[1];
    // One run per call: the variant number is the second argument.
    using Run = std::function<void(Output, int)>;
    std::vector<Run> runs;
    auto add = [&]<class M>(std::type_identity<M>) {
        for (bool options : {false, true})
            runs.push_back([=](Output o, int k) { run<M>(o, k, options, {}); });
    };
    auto add_with = [&]<class M>(std::type_identity<M>, bool options, std::type_identity_t<More<M>> more) {
        runs.push_back([=](Output o, int k) { run<M>(o, k, options, more); });
    };
    add(std::type_identity<sedan::Sedan>());
    add(std::type_identity<bmw::BMW_E90>());
    add(std::type_identity<artcar::ARTcar>());
    add(std::type_identity<gclass::G500>());
    add(std::type_identity<gator::Gator>());
    add(std::type_identity<citybus::CityBus>());
    add(std::type_identity<jeep::Cherokee>());
    add(std::type_identity<unimog::U401>());
    add(std::type_identity<uaz::UAZBUS>());
    add(std::type_identity<uaz::UAZBUS_SAE>());
    add(std::type_identity<duro::Duro>());
    add(std::type_identity<fmtv::LMTV>());
    add(std::type_identity<mrole::mrole_Reduced>());
    add(std::type_identity<mrole::mrole_Full>());
    const std::type_identity<mrole::mrole_Reduced> reduced{};
    const std::type_identity<mrole::mrole_Full> full{};
    add_with(reduced, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::FWD), m.SetBrakeType(BrakeType::SHAFTS); });
    add_with(reduced, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::RWD); });
    add_with(reduced, false, [](auto& m) { m.SetDriveType(DrivelineTypeWV::SIMPLE); });
    add_with(full, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::FWD); });
    add_with(full, false, [](auto& m) { m.SetDriveType(DrivelineTypeWV::RWD); });
    add_with(full, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::AWD6); });
    add_with(full, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::AWD8); });
    add_with(full, true, [](auto& m) { m.SetDriveType(DrivelineTypeWV::SIMPLE); });
    add_with(full, false, [](auto& m) { m.SetDriveType(DrivelineTypeWV::SIMPLE_XWD), m.SetRigidSteeringColumn(true); });
    const std::type_identity<fmtv::MTV> mtv{};
    add(mtv);
    for (bool options : {false, true})
        add_with(mtv, options, [](auto& m) { m.UseWalkingBeamRearSuspension(true); });
    add_with(std::type_identity<artcar::ARTcar>(), true, [](auto& m) {
        m.SetMaxMotorVoltageRatio(0.6), m.SetStallTorque(0.8), m.SetTireRollingResistance(0.02);
    });
    add(std::type_identity<kraz::Kraz>());
    add_with(std::type_identity<unimog::U401>(), true, [](auto& m) { m.SetTireType(TireModelType::FIALA); });
    if (!argv[2]) {
        std::printf("%zu\n", runs.size());
        return 0;
    }
    const int k = std::stoi(argv[2]);
    const std::string stem = out + "/" + (k < 10 ? "0" : "") + argv[2];
    Output o{std::fopen((stem + ".csv").c_str(), "w"), std::fopen((stem + ".txt").c_str(), "w")};
    if (!o.csv || !o.names)
        return 1;
    runs.at(k)(o, k);
    return std::fclose(o.csv) || std::fclose(o.names);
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
mkdir "$tmp/runs"
printf '%s\n' "${sources[@]}" |
    xargs -P 4 -I{} sh -c 'out=$1/$(basename "$2" .cpp).o; shift 2; exec "$@" -o "$out"' _ "$tmp" {} \
        "${CXX:-$compiler}" "${flags[@]}" -c {}
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/reference"
export CHRONO_DATA_DIR="$root/data/"
count=$("$tmp/reference" "$tmp/runs")
seq 0 $((count - 1)) | xargs -P "$(nproc)" -I{} sh -c '"$1" "$2" "$3" > "$2/$3.log"' _ "$tmp/reference" "$tmp/runs" {}
cat "$tmp"/runs/*.csv > "$out/fleet-wrappers.csv"
cat "$tmp"/runs/*.txt > "$out/fleet-wrappers-names.txt"
