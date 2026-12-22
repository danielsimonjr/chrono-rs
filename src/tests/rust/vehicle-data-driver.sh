#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-data-driver.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChDataDriver, three row shapes:
#   case, 0, entry index, time, steering, throttle, braking, clutch
#   case, 1, sample index, time, steering, throttle, braking, clutch
#   case, 2, entry count
# Cases 0-8 read the texts below through the file constructor, with an
# automatic (odd case) or a manual (even case) transmission attached to a
# HMMWV vehicle; case 13 uses the entry constructor with sorted = false.
# The texts must stay identical to TEXTS in rust/tests/vehicle_data_driver.rs.
set -euo pipefail
build=$(realpath "${1:?Provide shared Chrono build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/data.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#define private public
#include "chrono_vehicle/driver/ChDataDriver.h"
#undef private
#include "chrono_vehicle/powertrain/AutomaticTransmissionSimpleMap.h"
#include "chrono_vehicle/powertrain/EngineSimpleMap.h"
#include "chrono_vehicle/powertrain/ManualTransmissionShafts.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

// Attach a powertrain assembly without initializing the vehicle: the data
// driver only asks the transmission whether it is automatic.
struct Access : public WheeledVehicle {
    void Set(std::shared_ptr<ChPowertrainAssembly> p) { m_powertrain_assembly = p; }
};

static const char* TEXTS[] = {
    // 0 manual: five columns, an empty line, junk after the clutch, a short line stops the read.
    "0 0 0 0 0\n\n1 0.5 0.25 0 0.5x\n2.5 -0.5 1 0 1\n3 0 0\n4 1 1 1 1\n",
    // 1 automatic: four columns, extra columns ignored, a bad token stops the read.
    "0 0.1 0 1\n1 0.2 0.5 0 7 8\n2 -0.3 1 0\n3 abc 0 0\n4 1 1 1\n",
    // 2 manual: values outside [-1, 1] and [0, 1] pass through, signed and short numbers.
    "+0 1.5 -0.25 2 -1\n.5 -2 1e-1 5. 0.75\n1.25E+0 0 0.5 0.5 0.5\n",
    // 3 automatic: a line of blanks stops the read.
    "0 0 0 0\n1 1 1 1\n   \n2 0 0 0\n",
    // 4 manual: four columns only, so no entry is read.
    "0 0 0 0\n1 1 1 1\n",
    // 5 automatic: CRLF endings; the empty CRLF line stops the read.
    "0 0 0.5 0\r\n1 0.5 1 0\r\n\r\n2 1 1 1\r\n",
    // 6 manual: an overflowing value stops the read.
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e999 0 0\n3 0 0 0 0\n",
    // 7 automatic: a repeated time, read with sorted = true.
    "0 0 0 0\n1 0.2 0.4 0\n1 0.6 0.8 0.2\n2 1 1 1\n",
    // 8 manual: an exponent without digits stops the read.
    "0 0 0 0 0\n1 0 1 0 1\n2 0 1e 0 0\n3 0 0 0 0\n",
    // 9 automatic: "inf" is not a number for std::istream, so the read stops.
    "0 0 0 0\n1 inf 0 0\n2 0 0 0\n",
    // 10 manual: a hexadecimal value reads as 0, then "x1" stops the read.
    "0 0 0 0 0\n1 0x1 0 0 0\n",
    // 11 automatic: signs before a point, a point before an exponent, an
    // underflow to zero, vertical tab and form feed as blanks.
    "+.5 -.5e1 1.e-1 1e-400\n\v1\f 2 3 4\n",
    // 12 manual: unsorted times, kept in file order (sorted = true) and
    // searched with std::lower_bound.
    "0 0 0 0 0\n2 1 1 1 1\n1 0.5 0.5 0.5 0.5\n3 1 0 0 0\n",
};

static void Entries(int c, const std::vector<ChDataDriver::Entry>& data) {
    for (size_t i = 0; i < data.size(); ++i) {
        const auto& e = data[i];
        std::cout << c << ",0," << i << ',' << e.m_time << ',' << e.m_steering << ',' << e.m_throttle << ','
                  << e.m_braking << ',' << e.m_clutch << '\n';
    }
    std::cout << c << ",2," << data.size() << '\n';
}

static void Samples(int c, ChDataDriver& d) {
    const double times[] = {-1, 0, 0.25, 0.5, 0.999, 1, 1.0000001, 1.5, 2, 2.25, 2.5, 3, 4, 10};
    int i = 0;
    for (double t : times) {
        d.Synchronize(t);
        auto u = d.GetInputs();
        std::cout << c << ",1," << i++ << ',' << t << ',' << u.m_steering << ',' << u.m_throttle << ','
                  << u.m_braking << ',' << u.m_clutch << '\n';
    }
}

int main(int argc, char** argv) {
    const std::string dir = argv[1];
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    std::cout << std::setprecision(17);
    std::cout.setstate(std::ios::failbit);  // the JSON readers print the file names
    ChSystemNSC sys;
    WheeledVehicle vehicle(&sys, GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle.json"));
    auto engine = chrono_types::make_shared<EngineSimpleMap>(GetVehicleDataFile("hmmwv/powertrain/HMMWV_EngineSimpleMap.json"));
    auto automatic = chrono_types::make_shared<ChPowertrainAssembly>(
        engine, chrono_types::make_shared<AutomaticTransmissionSimpleMap>(
                    GetVehicleDataFile("hmmwv/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json")));
    auto manual = chrono_types::make_shared<ChPowertrainAssembly>(
        engine, chrono_types::make_shared<ManualTransmissionShafts>(
                    GetVehicleDataFile("sedan/powertrain/Sedan_ManualTransmissionShafts.json")));
    std::cout.clear();
    for (int c = 0; c < 13; ++c) {
        static_cast<Access&>(vehicle).Set(c % 2 ? automatic : manual);
        const std::string file = dir + "/case" + std::to_string(c) + ".txt";
        std::ofstream(file, std::ios::binary) << TEXTS[c];
        std::cout.setstate(std::ios::failbit);  // the constructor prints the file name
        ChDataDriver driver(vehicle, file);
        std::cout.clear();
        Entries(c, driver.m_data);
        if (driver.m_data.empty())
            continue;  // Synchronize reads m_data[0] of an empty vector
        Samples(c, driver);
    }
    std::vector<ChDataDriver::Entry> entries{
        {2, 0.5, 0.5, 0, 0}, {0, 0, 0, 1, 1}, {1, -0.5, 1, 0, 0}, {1, 0.25, 0.75, 0.25, 0.5}, {3, 1, 0, 0, 0.25}};
    ChDataDriver sorted(vehicle, entries, false);
    Entries(13, sorted.m_data);
    Samples(13, sorted);
}
CPP
mkdir -p "$out/chrono_vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" \
    -I"$root/src/chrono_thirdparty" -I"$build" -isystem "$eigen" "$out/data.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/data"
"$out/data" "$out" "$root/data" > "$out/cpp.csv"
