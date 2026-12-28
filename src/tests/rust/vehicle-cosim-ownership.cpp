// Exercise the real JSON vehicle factories and both object-based node constructors.
// MPI is only needed for the base node's rank lookup. Exclude its process-wide
// allocations from LeakSanitizer while leaving all vehicle allocations visible.
#include <stdexcept>
#include <string>

#if defined(__SANITIZE_ADDRESS__)
    #include <sanitizer/lsan_interface.h>
#endif

#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimTrackedVehicleNode.h"
#include "chrono_vehicle/cosim/mbs/ChVehicleCosimWheeledVehicleNode.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

static void check(bool condition, const char* message) {
    if (!condition)
        throw std::runtime_error(message);
}

template <class Base>
class Node : public Base {
  public:
    using Base::Base;
    ChSystem* System() const { return this->m_system; }
};

template <class Vehicle, class Base>
void check_association(const std::string& vehicle_file, const std::string& engine_file, const std::string& transmission_file) {
    using Assembly = ChPowertrainAssembly;
    auto engine = ReadEngineJSON(engine_file);
    auto transmission = ReadTransmissionJSON(transmission_file);
    auto powertrain = chrono_types::make_shared<Assembly>(engine, transmission);
    auto vehicle = chrono_types::make_shared<Vehicle>(nullptr, vehicle_file);
    check(!vehicle->GetSystem(), "constructor unexpectedly attached a system");
    auto reject = [](std::shared_ptr<Vehicle> v, std::shared_ptr<Assembly> p) {
        auto system = v ? v->GetSystem() : nullptr;
        try {
            Node<Base> invalid(v, p);
            throw std::runtime_error("invalid node escaped its constructor");
        } catch (const std::invalid_argument& err) {
            check(*err.what() && (!v || v->GetSystem() == system), "invalid input changed the vehicle or lacked a diagnostic");
        }
    };
    reject(nullptr, powertrain);
    reject(vehicle, nullptr);
    reject(vehicle, chrono_types::make_shared<Assembly>(engine, nullptr));
    reject(vehicle, chrono_types::make_shared<Assembly>(nullptr, transmission));

    ChSystemSMC external;
    external.SetName("user system");
    auto attached = chrono_types::make_shared<Vehicle>(&external, vehicle_file);
    reject(attached, powertrain);
    check(attached->GetSystem() == &external && external.GetName() == "user system", "changed external system");

    {
        Node<Base> node(vehicle, powertrain);
        check(node.GetVehicle() == vehicle && vehicle->GetSystem() == node.System(), "vehicle does not use the node's system");
        check(!node.System()->GetName().empty(), "deferred association missed system naming");
        reject(vehicle, powertrain);
    }
    check(!vehicle->GetSystem(), "a retained vehicle points to a destroyed system");
    Node<Base> json(vehicle_file, engine_file, transmission_file);
    check(json.GetVehicle()->GetSystem() == json.System(), "JSON constructor selected another system");
}

int main(int argc, char** argv) {
#if defined(__SANITIZE_ADDRESS__)
    __lsan_disable();
#endif
    MPI_Init(&argc, &argv);
#if defined(__SANITIZE_ADDRESS__)
    __lsan_enable();
#endif
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    check_association<TrackedVehicle, ChVehicleCosimTrackedVehicleNode>(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"),
                                                                      GetVehicleDataFile("M113/powertrain/M113_EngineShafts.json"),
                                                                      GetVehicleDataFile("M113/powertrain/M113_AutomaticTransmissionShafts.json"));
    check_association<WheeledVehicle, ChVehicleCosimWheeledVehicleNode>(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"),
                                                                      GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineShafts.json"),
                                                                      GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionShafts.json"));
    std::cout << "M113 and HMMWV ownership tests passed" << std::endl;
    MPI_Finalize();
}
