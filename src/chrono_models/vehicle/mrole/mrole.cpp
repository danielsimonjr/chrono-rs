// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2014 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
// Authors: Radu Serban
// =============================================================================
//
// Wrapper classes for modeling an entire mrole vehicle assembly
// (including the vehicle itself, the powertrain, and the tires).
//
// =============================================================================

#include "chrono/ChConfig.h"

#include "chrono_vehicle/ChVehicleDataPath.h"

#include "chrono_models/vehicle/mrole/mrole.h"
#include "chrono_models/vehicle/mrole/mrole_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_TMeasyTire.h"

#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineSimpleMap.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineSimple.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionShafts.h"

namespace chrono {
namespace vehicle {
namespace mrole {

// -----------------------------------------------------------------------------
mrole::mrole()
    : m_system(nullptr),
      m_vehicle(nullptr),
      m_contactMethod(ChContactMethod::NSC),
      m_collsysType(ChCollisionSystem::Type::BULLET),
      m_chassisCollisionType(CollisionType::NONE),
      m_fixed(false),
      m_brake_locking(false),
      m_brake_type(BrakeType::SIMPLE),
      m_driveType(DrivelineTypeWV::AWD),
      m_engineType(EngineModelType::SHAFTS),
      m_transmissionType(TransmissionModelType::AUTOMATIC_SHAFTS),
      m_tireType(TireModelType::RIGID),
      m_tire_collision_type(ChTire::CollisionType::SINGLE_POINT),
      m_tire_step_size(-1),
      m_initFwdVel(0),
      m_initPos(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT)),
      m_initOmega({0, 0, 0, 0}),
      m_ctis(CTIS::ROAD),
      m_apply_drag(false) {}

mrole::mrole(ChSystem* system)
    : m_system(system),
      m_vehicle(nullptr),
      m_contactMethod(ChContactMethod::NSC),
      m_collsysType(ChCollisionSystem::Type::BULLET),
      m_chassisCollisionType(CollisionType::NONE),
      m_fixed(false),
      m_brake_locking(false),
      m_brake_type(BrakeType::SIMPLE),
      m_driveType(DrivelineTypeWV::AWD),
      m_engineType(EngineModelType::SHAFTS),
      m_transmissionType(TransmissionModelType::AUTOMATIC_SHAFTS),
      m_tireType(TireModelType::RIGID),
      m_tire_collision_type(ChTire::CollisionType::SINGLE_POINT),
      m_tire_step_size(-1),
      m_initFwdVel(0),
      m_initPos(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT)),
      m_initOmega({0, 0, 0, 0}),
      m_ctis(CTIS::ROAD),
      m_apply_drag(false) {}

mrole::~mrole() {
    delete m_vehicle;
}

// -----------------------------------------------------------------------------
void mrole::SetAerodynamicDrag(double Cd, double area, double air_density) {
    m_Cd = Cd;
    m_area = area;
    m_air_density = air_density;

    m_apply_drag = true;
}

// -----------------------------------------------------------------------------
void mrole::Initialize() {
    // Create and initialize the mrole vehicle
    m_vehicle = CreateVehicle();
    m_vehicle->SetCollisionSystemType(m_collsysType);
    m_vehicle->SetInitWheelAngVel(m_initOmega);
    m_vehicle->Initialize(m_initPos, m_initFwdVel);

    // If specified, enable aerodynamic drag
    if (m_apply_drag) {
        m_vehicle->GetChassis()->SetAerodynamicDrag(m_Cd, m_area, m_air_density);
    }

    // Create and initialize the powertrain system
    std::shared_ptr<ChEngine> engine;
    std::shared_ptr<ChTransmission> transmission;
    switch (m_engineType) {
        case EngineModelType::SHAFTS:
            engine = chrono_types::make_shared<mrole_EngineShafts>("Engine");
            break;
        case EngineModelType::SIMPLE_MAP:
            engine = chrono_types::make_shared<mrole_EngineSimpleMap>("Engine");
            break;
        case EngineModelType::SIMPLE:
            engine = chrono_types::make_shared<mrole_EngineSimple>("Engine");
            break;
    }

    switch (m_transmissionType) {
        case TransmissionModelType::AUTOMATIC_SHAFTS:
            transmission = chrono_types::make_shared<mrole_AutomaticTransmissionShafts>("Transmission");
            break;
        case TransmissionModelType::AUTOMATIC_SIMPLE_MAP:
            transmission = chrono_types::make_shared<mrole_AutomaticTransmissionSimpleMap>("Transmission");
            break;
        default:
            break;
    }

    if (engine && transmission) {
        auto powertrain = chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission);
        m_vehicle->InitializePowertrain(powertrain);
    }

    // Create the tires and set parameters depending on type.
    auto init_tires = [&](auto make_tire) {
        const auto& axles = m_vehicle->GetAxles();
        const bool is_4_axle = (axles.size() == 4);
        const bool is_2_axle = (axles.size() == 2);
        const char* names_4[4][2] = {{"FL1", "FR1"}, {"FL2", "FR2"}, {"RL1", "RR1"}, {"RL2", "RR2"}};
        const char* names_2[2][2] = {{"FL", "FR"}, {"RL", "RR"}};
        for (size_t i = 0; i < axles.size(); ++i) {
            for (int side : {LEFT, RIGHT}) {
                std::string name;
                if (is_4_axle) {
                    name = names_4[i][side];
                } else if (is_2_axle) {
                    name = names_2[i][side];
                } else {
                    name = (side == LEFT ? "L" : "R") + std::to_string(i + 1);
                }
                auto tire = make_tire(name);
                m_vehicle->InitializeTire(tire, axles[i]->m_wheels[side], VisualizationType::NONE);
                if (i == 0 && side == LEFT)
                    m_tire_mass = tire->GetMass();
            }
        }
    };

    switch (m_tireType) {
        case TireModelType::RIGID:
        case TireModelType::RIGID_MESH: {
            bool use_mesh = (m_tireType == TireModelType::RIGID_MESH);
            init_tires([use_mesh](const std::string& name) {
                return chrono_types::make_shared<mrole_RigidTire>(name, use_mesh);
            });
            break;
        }
        /*
        case TireModelType::FIALA: {
            auto tire_FL = chrono_types::make_shared<mrole_FialaTire>("FL");
            auto tire_FR = chrono_types::make_shared<mrole_FialaTire>("FR");
            auto tire_RL = chrono_types::make_shared<mrole_FialaTire>("RL");
            auto tire_RR = chrono_types::make_shared<mrole_FialaTire>("RR");

            m_vehicle->InitializeTire(tire_FL, m_vehicle->GetAxle(0)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_FR, m_vehicle->GetAxle(0)->m_wheels[RIGHT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RL, m_vehicle->GetAxle(1)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RR, m_vehicle->GetAxle(1)->m_wheels[RIGHT], VisualizationType::NONE);

            m_tire_mass = tire_FL->GetMass();

            break;
        }
         */
        case TireModelType::TMEASY: {
            switch (m_ctis) {
                case CTIS::ROAD: {
                    init_tires([](const std::string& name) {
                        return chrono_types::make_shared<mrole_TMeasyTire>(name);
                    });
                } break;
                case CTIS::OFFROAD_SOIL: {
                    init_tires([](const std::string& name) {
                        return chrono_types::make_shared<mrole_TMeasyTireSoil>(name);
                    });
                } break;
                case CTIS::OFFROAD_SAND: {
                    init_tires([](const std::string& name) {
                        return chrono_types::make_shared<mrole_TMeasyTireSand>(name);
                    });
                } break;
            }

            break;
        }
        /*
        case TireModelType::PAC89: {
            auto tire_FL = chrono_types::make_shared<mrole_Pac89Tire>("FL");
            auto tire_FR = chrono_types::make_shared<mrole_Pac89Tire>("FR");
            auto tire_RL = chrono_types::make_shared<mrole_Pac89Tire>("RL");
            auto tire_RR = chrono_types::make_shared<mrole_Pac89Tire>("RR");

            m_vehicle->InitializeTire(tire_FL, m_vehicle->GetAxle(0)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_FR, m_vehicle->GetAxle(0)->m_wheels[RIGHT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RL, m_vehicle->GetAxle(1)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RR, m_vehicle->GetAxle(1)->m_wheels[RIGHT], VisualizationType::NONE);

            m_tire_mass = tire_FL->GetMass();

            break;
        }
        case TireModelType::PAC02: {
            auto tire_FL = chrono_types::make_shared<mrole_Pac02Tire>("FL");
            auto tire_FR = chrono_types::make_shared<mrole_Pac02Tire>("FR");
            auto tire_RL = chrono_types::make_shared<mrole_Pac02Tire>("RL");
            auto tire_RR = chrono_types::make_shared<mrole_Pac02Tire>("RR");

            m_vehicle->InitializeTire(tire_FL, m_vehicle->GetAxle(0)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_FR, m_vehicle->GetAxle(0)->m_wheels[RIGHT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RL, m_vehicle->GetAxle(1)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RR, m_vehicle->GetAxle(1)->m_wheels[RIGHT], VisualizationType::NONE);

            m_tire_mass = tire_FL->GetMass();

            break;
        }
        case TireModelType::ANCF: {
            auto tire_FL = chrono_types::make_shared<mrole_ANCFTire>("FL");
            auto tire_FR = chrono_types::make_shared<mrole_ANCFTire>("FR");
            auto tire_RL = chrono_types::make_shared<mrole_ANCFTire>("RL");
            auto tire_RR = chrono_types::make_shared<mrole_ANCFTire>("RR");

            m_vehicle->InitializeTire(tire_FL, m_vehicle->GetAxle(0)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_FR, m_vehicle->GetAxle(0)->m_wheels[RIGHT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RL, m_vehicle->GetAxle(1)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RR, m_vehicle->GetAxle(1)->m_wheels[RIGHT], VisualizationType::NONE);

            m_tire_mass = tire_FL->GetMass();

            break;
        }
        case TireModelType::REISSNER: {
            auto tire_FL = chrono_types::make_shared<mrole_ReissnerTire>("FL");
            auto tire_FR = chrono_types::make_shared<mrole_ReissnerTire>("FR");
            auto tire_RL = chrono_types::make_shared<mrole_ReissnerTire>("RL");
            auto tire_RR = chrono_types::make_shared<mrole_ReissnerTire>("RR");

            m_vehicle->InitializeTire(tire_FL, m_vehicle->GetAxle(0)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_FR, m_vehicle->GetAxle(0)->m_wheels[RIGHT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RL, m_vehicle->GetAxle(1)->m_wheels[LEFT], VisualizationType::NONE);
            m_vehicle->InitializeTire(tire_RR, m_vehicle->GetAxle(1)->m_wheels[RIGHT], VisualizationType::NONE);

            m_tire_mass = tire_FL->GetMass();

            break;
        }
         */
        default:
            break;
    }

    for (auto& axle : m_vehicle->GetAxles()) {
        for (auto& wheel : axle->GetWheels()) {
            wheel->GetTire()->SetCollisionType(m_tire_collision_type);
            if (m_tire_step_size > 0)
                wheel->GetTire()->SetStepsize(m_tire_step_size);
        }
    }

    m_vehicle->EnableBrakeLocking(m_brake_locking);

    // Recalculate vehicle mass, to properly account for all subsystems
    m_vehicle->InitializeInertiaProperties();
}

double mrole::GetMaxTireSpeed() {
    switch (m_ctis) {
        default:
        case CTIS::ROAD:
            return 110.0 / 3.6;
        case CTIS::OFFROAD_SOIL:
            return 70.0 / 3.6;
        case CTIS::OFFROAD_SAND:
            return 30.0 / 3.6;
    }
}

// -----------------------------------------------------------------------------
void mrole::Synchronize(double time, const DriverInputs& driver_inputs, const ChTerrain& terrain) {
    m_vehicle->Synchronize(time, driver_inputs, terrain);
}

// -----------------------------------------------------------------------------
void mrole::Advance(double step) {
    m_vehicle->Advance(step);
}

// =============================================================================

mrole_Vehicle* mrole_Full::CreateVehicle() {
    if (m_system) {
        return new mrole_VehicleFull(m_system, m_fixed, m_driveType, m_brake_type, m_steeringType, m_rigidColumn,
                                     m_chassisCollisionType);
    }

    return new mrole_VehicleFull(m_fixed, m_driveType, m_brake_type, m_steeringType, m_rigidColumn, m_contactMethod,
                                 m_chassisCollisionType);
}

mrole_Vehicle* mrole_Reduced::CreateVehicle() {
    if (m_system) {
        return new mrole_VehicleReduced(m_system, m_fixed, m_driveType, m_brake_type, m_chassisCollisionType);
    }

    return new mrole_VehicleReduced(m_fixed, m_driveType, m_brake_type, m_contactMethod, m_chassisCollisionType);
}

}  // namespace mrole
}  // end namespace vehicle
}  // end namespace chrono
