// Initialize of a wrapper of chrono_models/vehicle. mrole::Initialize puts tires on the axles 2 and 3 (mrole.cpp:158, 202,
// 228, 254), which mrole_VehicleReduced does not have, and crashes: for mrole_Reduced its steps are taken here one by one
// with rigid or TMeasy tires on the two axles. Needs -fno-access-control.
#pragma once
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_models/vehicle/mrole/mrole.h"
#include "chrono_models/vehicle/mrole/mrole_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_TMeasyTire.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineShafts.h"
#include "chrono_models/vehicle/mrole/powertrain/mrole_EngineSimpleMap.h"

using namespace chrono;
using namespace chrono::vehicle;

template <class M>
static void initialize(M& m) {
    m.Initialize();
}

template <>
void initialize(mrole::mrole_Reduced& m) {
    m.m_vehicle = m.CreateVehicle();
    m.m_vehicle->SetCollisionSystemType(m.m_collsysType);
    m.m_vehicle->SetInitWheelAngVel(m.m_initOmega);
    m.m_vehicle->Initialize(m.m_initPos, m.m_initFwdVel);
    if (m.m_apply_drag)
        m.m_vehicle->GetChassis()->SetAerodynamicDrag(m.m_Cd, m.m_area, m.m_air_density);
    std::shared_ptr<ChEngine> engine;
    std::shared_ptr<ChTransmission> transmission;
    if (m.m_engineType == EngineModelType::SHAFTS) {
        engine = chrono_types::make_shared<mrole::mrole_EngineShafts>("Engine");
        transmission = chrono_types::make_shared<mrole::mrole_AutomaticTransmissionShafts>("Transmission");
    } else {
        engine = chrono_types::make_shared<mrole::mrole_EngineSimpleMap>("Engine");
        transmission = chrono_types::make_shared<mrole::mrole_AutomaticTransmissionSimpleMap>("Transmission");
    }
    m.m_vehicle->InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(engine, transmission));
    for (auto& axle : m.m_vehicle->GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            const bool mesh = m.m_tireType == TireModelType::RIGID_MESH;
            std::shared_ptr<ChTire> tire;
            if (mesh || m.m_tireType == TireModelType::RIGID)
                tire = chrono_types::make_shared<mrole::mrole_RigidTire>("Tire", mesh);
            else
                tire = chrono_types::make_shared<mrole::mrole_TMeasyTire>("Tire");
            m.m_vehicle->InitializeTire(tire, wheel, VisualizationType::NONE);
            tire->SetCollisionType(m.m_tire_collision_type);
            if (m.m_tire_step_size > 0)
                tire->SetStepsize(m.m_tire_step_size);
        }
    m.m_vehicle->EnableBrakeLocking(m.m_brake_locking);
    m.m_vehicle->InitializeInertiaProperties();
}
