// Shared JSON HMMWV reference for wheeled-sync.sh and wheeled-relocate.sh.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/functions/ChFunctionSetpoint.h"

using namespace chrono;
using namespace chrono::vehicle;

// Reads the protected Dahl states through a member pointer, which a derived class may name.
struct PeekTire : ChTMeasyTire {
    using ChTMeasyTire::GetInternalStates;
};

enum class Scenario { Sync, Steering, Raw, Normalized, Relocate, Refresh, Mixed };

static FILE* output(const std::string& directory, const std::string& filename) {
    FILE* file = std::fopen((directory + "/" + filename).c_str(), "w");
    if (!file)
        throw std::runtime_error("Cannot write " + filename);
    return file;
}

static void vector(FILE* file, const ChVector3d& v) {
    std::fprintf(file, ",%.17g,%.17g,%.17g", v.x(), v.y(), v.z());
}

static void run(Scenario scenario, int variant, const std::string& out, const std::string& path) {
    const bool refresh = scenario == Scenario::Refresh;
    const bool relocate = scenario == Scenario::Relocate || scenario == Scenario::Mixed || refresh;
    const bool legacy = scenario == Scenario::Sync || scenario == Scenario::Mixed;
    const bool initial = scenario == Scenario::Raw || scenario == Scenario::Normalized;
    const auto tag = initial ? std::string(scenario == Scenario::Raw ? "raw" : "normalized") : std::to_string(variant);
    const auto prefix = (relocate ? "relocate-" : "steering-") + tag;
    FILE* rows = legacy ? stdout : output(out, prefix + ".csv");
    FILE* state_file = nullptr;
    if (!legacy && (!relocate || variant == 150 || variant == 4096))
        state_file = output(out, prefix + "-state.csv");
    if (scenario == Scenario::Sync && variant != 1)
        state_file = output(out, variant == 0 ? "state.csv" : "converged.csv");
    FILE* names_file = variant == 0 && !relocate ? output(out, "names.txt") : nullptr;
    FILE* forces = !legacy && relocate && state_file ? output(out, prefix + "-forces.csv") : nullptr;
    FILE* reactions = !legacy && !initial && state_file ? output(out, prefix + "-reactions.csv") : nullptr;
    WheeledVehicle vehicle(path, ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    auto engine = ReadEngineJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"));
    auto transmission = ReadTransmissionJSON(GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
    vehicle.InitializePowertrain(powertrain);
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    auto sys = vehicle.GetSystem();
    auto solver = sys->GetSolver()->AsIterative();
    if (!legacy && solver->GetMaxIterations() != 150)
        throw std::runtime_error("The default ChVehicle solver changed");
    if (scenario == Scenario::Sync && variant != 0)
        solver->SetMaxIterations(variant == 1 ? 2000 : 4096);
    if (!legacy && variant != 150)
        solver->SetMaxIterations(relocate ? variant : 4096);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 200, 200);
    terrain.Initialize();

    auto shafts = std::dynamic_pointer_cast<ChAutomaticTransmissionShafts>(transmission);
    auto engine_shafts = std::dynamic_pointer_cast<ChEngineShafts>(engine);
    const double step = 1e-3;
    int shift = -1;
    double shift_time = 0, last_sync = 0, throttle = 0;
    std::shared_ptr<ChFunctionSetpoint> setpoint;
    for (auto& link : sys->GetLinks())
        if (auto motor = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(link))
            setpoint = std::dynamic_pointer_cast<ChFunctionSetpoint>(motor->GetAngleFunction());
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (auto& b : sys->GetBodies())
        if (!b->IsFixed())
            bodies.push_back(b);
    std::vector<std::shared_ptr<ChTMeasyTire>> tires;
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels())
            tires.push_back(std::dynamic_pointer_cast<ChTMeasyTire>(wheel->GetTire()));
    const auto& shafts_all = sys->GetShafts();
    if (state_file) {
        std::fprintf(state_file, "%d,-1,%d,%d,%d", variant, (int)bodies.size(), (int)shafts_all.size(), (int)tires.size());
        for (auto& b : bodies) {
            std::fprintf(state_file, ",%.17g", b->GetMass());
            if (names_file)
                std::fprintf(names_file, "body %s\n", b->GetName().c_str());
        }
        for (auto& s : shafts_all) {
            std::fprintf(state_file, ",%.17g", s->GetInertia());
            if (names_file)
                std::fprintf(names_file, "shaft %s\n", s->GetName().c_str());
        }
        std::fprintf(state_file, "\n");
    }
    auto print = [&](int i, double t) {
        if (scenario == Scenario::Mixed) {
            const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
            const auto& q = ref.GetRot();
            std::printf("%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", i, t, ref.GetPos().x(), ref.GetPos().y(),
                        ref.GetPos().z(), q.e0(), q.e1(), q.e2(), q.e3(), vehicle.GetSpeed());
            for (int a = 0; a < 2; a++)
                for (auto side : {LEFT, RIGHT})
                    std::printf(",%.17g", vehicle.GetSpindleOmega(a, side));
            vector(stdout, vehicle.GetChassisBody()->GetPosDt());
            std::printf("\n");
            return;
        }
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        std::fprintf(rows, "%d,%d,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", variant, i, t,
                    ref.GetPos().x(), ref.GetPos().y(), ref.GetPos().z(), ref.GetRot().e0(), ref.GetRot().e1(),
                    ref.GetRot().e2(), ref.GetRot().e3(), vehicle.GetSpeed());
        for (int a = 0; a < 2; a++)
            for (auto side : {LEFT, RIGHT})
                std::fprintf(rows, ",%.17g", vehicle.GetSpindleOmega(a, side));
        std::fprintf(rows, ",%d,%.17g,%.17g,%.17g,%.17g,%.17g,%d", transmission->GetCurrentGear(),
                    engine->GetMotorSpeed(), transmission->GetOutputMotorshaftSpeed(),
                    vehicle.GetDriveline()->GetOutputDriveshaftSpeed(), powertrain->GetOutputTorque(),
                    vehicle.GetMass(), shift);
        if (!legacy) {
            vector(rows, vehicle.GetChassisBody()->GetPosDt());
            std::fprintf(rows, ",%d,%d,%.17g", solver->GetMaxIterations(), i ? solver->GetIterations() : 0, i ? solver->GetError() : 0.);
        }
        std::fprintf(rows, "\n");
        if (state_file) {
            std::fprintf(state_file, "%d,%d,%.17g,%.17g,%.17g,%.17g,%d,%.17g,%.17g,%.17g,%.17g", variant, i, t, last_sync,
                         setpoint->GetVal(t), setpoint->GetDer(t), transmission->GetCurrentGear(), shift_time,
                         powertrain->GetOutputTorque(), throttle, engine->GetOutputMotorshaftTorque());
            for (auto& b : bodies) {
                const auto& p = b->GetPos();
                const auto& q = b->GetRot();
                const auto& v = b->GetPosDt();
                const auto w = b->GetAngVelParent();
                std::fprintf(state_file, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
                             p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(),
                             w.z());
            }
            for (auto& s : shafts_all)
                std::fprintf(state_file, ",%.17g,%.17g", s->GetPos(), s->GetPosDt());
            for (auto& tire : tires) {
                ChVector2d dahl;
                ((*tire).*(&PeekTire::GetInternalStates))(dahl);
                ChCoordsys<> frame;
                auto f = tire->ReportTireForceLocal(&terrain, frame);
                std::fprintf(state_file, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", dahl[0], dahl[1],
                             f.force.x(), f.force.y(), f.force.z(), f.moment.x(), f.moment.y(), f.moment.z());
            }
            for (auto& axle : vehicle.GetAxles())
                for (auto& brake : {axle->m_brake_left, axle->m_brake_right})
                    std::fprintf(state_file, ",%.17g", brake->GetBrakeTorque());
            std::fprintf(state_file, "\n");
        }
        std::fflush(rows);
    };

    // All four tire wrenches about their wheel centers, in world and chassis axes.
    auto tire_forces = [&](int phase) {
        const auto& ref = vehicle.GetChassisBody()->GetFrameRefToAbs();
        for (size_t j = 0; j < tires.size(); ++j) {
            const auto f = tires[j]->ReportTireForce(&terrain);
            std::fprintf(forces, "%d,%d,%zu", variant, phase, j);
            vector(forces, f.point);
            vector(forces, f.force);
            vector(forces, f.moment);
            vector(forces, ref.TransformPointParentToLocal(f.point));
            vector(forces, ref.TransformDirectionParentToLocal(f.force));
            vector(forces, ref.TransformDirectionParentToLocal(f.moment));
            std::fprintf(forces, "\n");
        }
    };
    const int jump = relocate ? 300 : 1650;
    const int stop = initial ? 1 : relocate ? 1500 : legacy ? 2600 : 1660;
    for (int i = 0; i <= stop; ++i) {
        double t = sys->GetChTime();
        const bool trace = i >= jump && i <= jump + 4;
        if (scenario == Scenario::Steering && i == 1640)
            solver->SetMaxIterations(variant);
        if ((legacy && i % 20 == 0) || (!legacy && (initial || trace || i == 0 || (relocate && i == 801) || (i % 20 == 0 && (relocate || i >= 1640)))))
            print(i, t);
        if (i == stop)
            break;
        if (relocate && i == 800) {
            if (forces)
                tire_forces(0);
            vehicle.Relocate(ChVector2d(10, -5), 1);
            if (!legacy && !refresh && sys->IsUpdated())
                throw std::runtime_error("Relocation left the system marked up to date");
            print(-1, t);
            if (forces)
                tire_forces(1);
        }
        DriverInputs in;
        in.m_throttle = relocate ? 0.5 : t < 0.2 ? 0 : (t < 2.2 ? std::min(1.0, (t - 0.2) / 0.3) : 0);
        in.m_steering = relocate ? (t >= 0.3 ? 0.3 : 0) : (t > 0.4 && t < 1.65) ? 0.6 * std::sin(CH_2PI * (t - 0.4)) : 0;
        in.m_braking = t < 2.3 ? 0 : 0.8;
        in.m_clutch = 0;
        if (scenario == Scenario::Mixed)
            solver->SetMaxIterations(t >= 0.3 && t < 0.4 ? 4096 : 150);
        int gear = transmission->GetCurrentGear();
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        if (forces && i == 800)
            tire_forces(2);
        if (reactions && trace)
            std::fprintf(reactions, "%d,%d,%.17g,%.17g,%.17g", variant, i, t, setpoint->GetVal(t), setpoint->GetDer(t));
        if (refresh && i == 800)
            sys->Update(UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS);
        terrain.Advance(step);
        vehicle.Advance(step);
        if (forces && i == 800)
            tire_forces(3);
        if (reactions && trace) {
            std::fprintf(reactions, ",%d,%.17g", solver->GetIterations(), solver->GetError());
            for (auto* constraint : sys->GetSystemDescriptor()->GetConstraints())
                std::fprintf(reactions, ",%.17g", constraint->GetLagrangeMultiplier());
            std::fprintf(reactions, "\n");
        }
        if (transmission->GetCurrentGear() != gear) {
            shift = i;
            shift_time = t;
        }
        last_sync = t;
        throttle = in.m_throttle;
    }
    for (auto file : {rows, state_file, names_file, forces, reactions})
        if (file && file != stdout)
            std::fclose(file);
}

// External ownership changes who advances the system. A contact-free step
// must still consume the new frame before the next solve.
static void check_external_system(const std::string& path) {
    ChSystemNSC system;
    WheeledVehicle vehicle(&system, path, false, false);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0);
    system.DoStepDynamics(1e-3);
    if (!system.IsUpdated())
        throw std::runtime_error("Expected the supplied system to start up to date");
    const double t = system.GetChTime();
    vehicle.Relocate(ChVector2d(10, -5), 1);
    if (system.IsUpdated() || system.GetChTime() != t)
        throw std::runtime_error("Relocation failed to invalidate the supplied system at constant time");
    system.DoStepDynamics(1e-3);
    if (!system.IsUpdated() || system.GetChTime() != t + 1e-3)
        throw std::runtime_error("The caller could not advance the supplied system");
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    const std::string out = argv[2];
    const std::string mode = argv[3];
    auto vehicle = GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json");
    if (mode == "mixed") {
        run(Scenario::Mixed, 0, out, vehicle);
    } else if (mode == "sync") {
        for (int v = 0; v <= 2; ++v)
            run(Scenario::Sync, v, out, vehicle);
    } else if (mode == "relocate" || mode == "refresh") {
        for (int i = 4; i < argc; ++i)
            run(mode == "relocate" ? Scenario::Relocate : Scenario::Refresh, std::stoi(argv[i]), out, vehicle);
        check_external_system(vehicle);
    } else if (mode == "steering") {
        run(Scenario::Raw, 4096, out, vehicle);
        run(Scenario::Normalized, 4096, out, argv[4]);
        for (int i = 5; i < argc; ++i)
            run(Scenario::Steering, std::stoi(argv[i]), out, vehicle);
    } else {
        throw std::runtime_error("Unknown reference scenario");
    }
}
