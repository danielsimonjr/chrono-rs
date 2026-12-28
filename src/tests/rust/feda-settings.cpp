// FEDA configuration regression. The script compiles this against both the
// archived FEDA sources and the checkout under test, with access to the
// collision method stored by ChTire.
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <memory>
#include <stdexcept>

#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_models/vehicle/feda/FEDA.h"
#include "chrono_models/vehicle/feda/FEDA_Vehicle.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/suspension/ChDoubleWishbone.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::feda;
using Method = ChTire::CollisionType;

static void Check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

class Profile : public ChTerrain {
  public:
    Profile(const ChVector3d& center, double radius) : m_origin(center - (radius - 0.03) * VECT_Z) {}

    double GetHeight(const ChVector3d& p) const override {
        auto d = p - m_origin;
        return m_origin.z() + 0.04 * d.x() + 0.01 * d.y() + 0.2 * d.x() * d.x();
    }

    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(), p.y(), GetHeight(p)}; }

    ChVector3d GetNormal(const ChVector3d& p) const override {
        return ChVector3d(-0.04 - 0.4 * (p.x() - m_origin.x()), -0.01, 1).GetNormalized();
    }

  private:
    ChVector3d m_origin;
};

static void CheckTires(bool archived, std::ostream& out) {
    for (bool external : {false, true}) {
        for (auto tire_type : {TireModelType::TMEASY, TireModelType::TMSIMPLE, TireModelType::PAC02}) {
            std::array<double, 4> baseline{};
            const std::array<Method, 4> methods = {Method::SINGLE_POINT, Method::SINGLE_POINT, Method::FOUR_POINTS,
                                                    Method::ENVELOPE};
            for (size_t i = 0; i < methods.size(); ++i) {
                ChSystemNSC system;
                system.SetGravitationalAcceleration({0, 0, -9.81});
                auto model = external ? std::make_unique<FEDA>(&system) : std::make_unique<FEDA>();
                model->SetTireType(tire_type);
                model->SetTireStepSize(0.0005);
                if (i > 0)
                    model->SetTireCollisionType(methods[i]);
                model->Initialize();
                auto expected = archived && tire_type == TireModelType::TMEASY ? Method::SINGLE_POINT : methods[i];
                size_t index = 0;
                for (const auto& axle : model->GetVehicle().GetAxles()) {
                    for (const auto& wheel : axle->GetWheels()) {
                        const auto tire = wheel->GetTire();
                        Check(tire && index < 4, "missing or extra FEDA wheel");
                        Check(tire->m_collision_type == expected, "wrong tire collision method");
                        Check(tire->GetStepsize() == 0.0005, "wrong tire step size");
                        double depth = 0;
                        if (tire_type == TireModelType::TMEASY) {
                            Profile road(wheel->GetPos(), tire->GetRadius());
                            tire->Synchronize(0., road);
                            depth = tire->GetDeflection();
                            Check(std::isfinite(depth) && depth > 0, "missing tire contact on uneven profile");
                            if (i == 0)
                                baseline[index] = depth;
                            if (i == 2)
                                Check((std::abs(depth - baseline[index]) < 1e-9) == archived, "four-point contact depth");
                        }
                        out << "tire," << external << ',' << static_cast<int>(tire_type) << ',' << i << ',' << index++
                            << ',' << static_cast<int>(tire->m_collision_type) << ',' << depth << '\n';
                    }
                }
                Check(index == 4, "FEDA wheel count");
            }
        }
    }
}

using Forces = std::array<double, 8>;

static Forces Springs(bool external, int initial, int requested, int damping, bool archived) {
    ChSystemNSC system;
    system.SetGravitationalAcceleration({0, 0, -9.81});
    auto car = external ? std::make_unique<FEDA_Vehicle>(&system, false, BrakeType::SIMPLE, CollisionType::NONE, initial, damping)
                        : std::make_unique<FEDA_Vehicle>(false, BrakeType::SIMPLE, ChContactMethod::NSC, CollisionType::NONE, initial, damping);
    if (requested != -99)
        car->SetRideHeight(requested);
    car->Initialize(ChCoordsys<>({0, 0, 1}, QUNIT));
    Forces result{};
    size_t i = 0;
    for (const auto& axle : car->GetAxles()) {
        auto suspension = std::static_pointer_cast<ChDoubleWishbone>(axle->m_suspension);
        for (auto side : {LEFT, RIGHT}) {
            auto spring = suspension->GetSpring(side);
            auto shock = suspension->GetShock(side);
            double rest = spring->GetRestLength();
            result[i++] = spring->GetForceFunctor()->evaluate(0., rest, rest - 0.02, 0., *spring);
            result[i++] = shock->GetForceFunctor()->evaluate(0., shock->GetRestLength(), shock->GetLength(), 0.1, *shock);
        }
    }
    for (double force : result)
        Check(std::isfinite(force), "nonfinite installed spring or shock");
    if (!archived) {
        try {
            car->SetRideHeight(2);
            Check(false, "late ride height change accepted");
        } catch (const std::logic_error&) {
        }
    }
    return result;
}

static void CheckSprings(bool archived, std::ostream& out) {
    for (int damping : {2, 3}) {
        std::array<Forces, 3> direct;
        for (int height : {0, 1, 2})
            direct[height] = Springs(false, height, -99, damping, archived);
        for (int i : {0, 2, 4, 6})
            Check(direct[0][i] < direct[1][i] && direct[1][i] < direct[2][i], "ride heights have identical forces");
        for (bool external : {false, true}) {
            for (int requested : {-4, 0, 1, 2, 9}) {
                const auto actual = Springs(external, 1, requested, damping, archived);
                const auto& expected = direct[archived ? 1 : std::clamp(requested, 0, 2)];
                for (size_t i = 0; i < actual.size(); ++i)
                    Check(std::abs(actual[i] - expected[i]) <= 1e-10 * std::max(1., std::abs(expected[i])),
                          "installed FEDA spring or damper differs from direct construction");
                out << "spring," << external << ',' << damping << ',' << requested;
                for (double force : actual)
                    out << ',' << force;
                out << '\n';
            }
        }
    }
}

// Sample the wrapper before each step and once after the final advance.
// Columns: step, time, reference xyz, speed, FL/FR/RL/RR spindle rates,
// gear, output motorshaft speed, output driveshaft torque and vehicle mass.
static void WriteRolling(std::ostream& out) {
    FEDA model;
    model.SetTireType(TireModelType::TMEASY);
    model.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, 0.48), QUNIT));
    model.SetInitFwdVel(6);
    model.SetInitWheelAngVel({12, 12, 12, 12});
    model.Initialize();
    model.GetSystem()->GetSolver()->AsIterative()->SetMaxIterations(1500);
    auto& vehicle = model.GetVehicle();
    auto transmission = model.GetTransmission();
    RigidTerrain terrain(model.GetSystem());
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(VNULL, QUNIT), 200, 200);
    terrain.Initialize();

    out << std::setprecision(17);
    constexpr double dt = 0.001;
    for (int i = 0; i <= 100; ++i) {
        const auto t = model.GetSystem()->GetChTime();
        const auto& p = vehicle.GetChassisBody()->GetFrameRefToAbs().GetPos();
        out << i << ',' << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << vehicle.GetSpeed();
        for (int axle = 0; axle < 2; ++axle)
            for (auto side : {LEFT, RIGHT})
                out << ',' << vehicle.GetSpindleOmega(axle, side);
        out << ',' << transmission->GetCurrentGear() << ',' << transmission->GetOutputMotorshaftSpeed() << ','
            << transmission->GetOutputDriveshaftTorque() << ',' << vehicle.GetMass() << '\n';
        if (i == 100)
            break;
        DriverInputs driver{};
        driver.m_throttle = i < 50 ? 0.4 : 0.8;
        terrain.Synchronize(t);
        model.Synchronize(t, driver, terrain);
        terrain.Advance(dt);
        model.Advance(dt);
    }
}

int main(int argc, char** argv) {
    Check(argc == 4 || argc == 5, "expected vehicle data directory, current/archived, output, [rolling output]");
    SetVehicleDataPath(std::string(argv[1]) + "/");
    bool archived = std::string(argv[2]) == "archived";
    std::ofstream out(argv[3]);
    out << std::setprecision(17);
    CheckTires(archived, out);
    CheckSprings(archived, out);
    out.close();
    Check(out.good(), "failed to write FEDA results");
    if (argc == 5) {
        std::ofstream rolling(argv[4]);
        WriteRolling(rolling);
        rolling.close();
        Check(rolling.good(), "failed to write FEDA rolling results");
    }
}
