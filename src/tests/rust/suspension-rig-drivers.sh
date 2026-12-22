#!/usr/bin/env bash
# Usage: bash suspension-rig-drivers.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Run the real ChSuspensionTestRigDataDriver on the suspension test tables of data/vehicle and on
# rust/tests/suspension_rig_steering.dat (unsorted rows, steering beyond [-1, 1], extra columns, a row that ends the
# read), and the real ChSuspensionTestRigInteractiveDriver through a fixed script of key actions and setter calls.
# Headerless cpp.csv, one record per line, the kind first:
#   0, table, axles, delay, then the driver numbers (one call of Synchronize, in call order).
#   1, case, axles, delay, action, repeat count, argument, active axle, GetLeft, GetRight, then the driver numbers
#      after the run of the action.
#   driver numbers: time, started flag, ended flag, steering, then per axle the left input, the right input, the left
#   rate and the right rate.
# Tables: 0 generic, 1 hmmwv, 2 mtv, 3 uaz (data/vehicle/<name>/suspensionTest/ST_inputs.dat), 4 the steering table.
# Actions: 0 NextAxle, 1 PreviousAxle, 2 IncrementLeft, 3 DecrementLeft, 4 IncrementRight, 5 DecrementRight,
#   6 IncrementSteering, 7 DecrementSteering, 8 Synchronize(argument), 9 SetDisplacementDelta(argument),
#   10 SetSteeringDelta(argument), 11 SetDisplacementLeft(active axle, argument, -0.5, 0.5),
#   12 SetDisplacementRight(active axle, argument) with the default range, 13 SetSteering(argument, -0.3, 0.8).
# Initialize, Synchronize and the delay are protected; the friend class ChSuspensionTestRig of the base class reaches
# them. This file defines a class of that name with the calls that ChSuspensionTestRig::Initialize and Advance make.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/drivers.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigDataDriver.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChSuspensionTestRigInteractiveDriver.h"

namespace chrono {
namespace vehicle {
class ChSuspensionTestRig {
  public:
    static void Init(ChSuspensionTestRigDriver& d, int n, double delay) {
        d.m_delay = delay;
        d.Initialize(n);
    }
    static void Sync(ChSuspensionTestRigDriver& d, double t) { d.Synchronize(t); }
};
}  // namespace vehicle
}  // namespace chrono

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void Numbers(const ChSuspensionTestRigDriver& d, int axles, double time) {
    csv << ',' << time << ',' << int(d.Started()) << ',' << int(d.Ended()) << ',' << d.GetSteering();
    for (int i = 0; i < axles; i++)
        csv << ',' << d.GetDisplacementLeft()[i] << ',' << d.GetDisplacementRight()[i] << ','
            << d.GetDisplacementSpeedLeft()[i] << ',' << d.GetDisplacementSpeedRight()[i];
    csv << '\n';
}

int main(int argc, char** argv) {
    if (argc < 4)
        throw std::runtime_error("usage: drivers CSV DATA_ROOT STEERING_TABLE");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string root = std::string(argv[2]) + "/vehicle/";
    const std::vector<std::string> tables = {root + "generic/suspensionTest/ST_inputs.dat",
                                             root + "hmmwv/suspensionTest/ST_inputs.dat",
                                             root + "mtv/suspensionTest/ST_inputs.dat",
                                             root + "uaz/suspensionTest/ST_inputs.dat", argv[3]};
    const std::vector<int> max_axles = {1, 2, 2, 2, 2};
    // Times in call order: before and at the delay, at and between knots, at and past the last row, then back.
    const std::vector<double> times = {-0.5, 0.0, 0.2, 0.5, 0.55, 1.0, 1.105263, 1.3, 1.5, 2.0, 2.2, 2.75,
                                       3.0, 3.25, 3.6, 4.0, 4.4, 4.5, 5.0, 5.5, 6.0, 6.3, 6.5, 7.0,
                                       7.25, 7.5, 7.6, 9.0, 2.0, 0.25};
    for (size_t f = 0; f < tables.size(); f++) {
        for (int axles = 1; axles <= max_axles[f]; axles++) {
            for (double delay : {0.0, 0.5}) {
                ChSuspensionTestRigDataDriver d(tables[f]);
                ChSuspensionTestRig::Init(d, axles, delay);
                for (double t : times) {
                    ChSuspensionTestRig::Sync(d, t);
                    csv << 0 << ',' << f << ',' << axles << ',' << delay;
                    Numbers(d, axles, t);
                }
            }
        }
    }
    struct Run {
        int action;
        int count;
        double arg;
    };
    const std::vector<Run> script = {
        {8, 1, 0.25}, {2, 3, 0},   {5, 2, 0},     {6, 5, 0},    {0, 1, 0},    {4, 150, 0},  {3, 7, 0},
        {1, 1, 0},    {2, 120, 0}, {8, 1, 0.75},  {7, 600, 0},  {9, 1, 0.3},  {3, 4, 0},    {10, 1, -0.1},
        {6, 3, 0},    {0, 3, 0},   {1, 2, 0},     {11, 1, 0.8}, {11, 1, -0.2}, {12, 1, 1.7}, {12, 1, -0.35},
        {13, 1, 0.9}, {13, 1, -2}, {13, 1, 0.55}, {9, 1, 0.0},  {2, 2, 0},    {8, 1, 0.5},  {8, 1, 0.5000001}};
    int c = 0;
    for (int axles : {1, 3}) {
        for (double delay : {0.0, 0.5}) {
            ChSuspensionTestRigInteractiveDriver d;
            ChSuspensionTestRig::Init(d, axles, delay);
            double time = 0;
            for (const auto& r : script) {
                for (int k = 0; k < r.count; k++) {
                    switch (r.action) {
                        case 0: d.NextAxle(); break;
                        case 1: d.PreviousAxle(); break;
                        case 2: d.IncrementLeft(); break;
                        case 3: d.DecrementLeft(); break;
                        case 4: d.IncrementRight(); break;
                        case 5: d.DecrementRight(); break;
                        case 6: d.IncrementSteering(); break;
                        case 7: d.DecrementSteering(); break;
                        case 8: ChSuspensionTestRig::Sync(d, r.arg); time = r.arg; break;
                        case 9: d.SetDisplacementDelta(r.arg); break;
                        case 10: d.SetSteeringDelta(r.arg); break;
                        case 11: d.SetDisplacementLeft(d.GetActiveAxle(), r.arg, -0.5, 0.5); break;
                        case 12: d.SetDisplacementRight(d.GetActiveAxle(), r.arg); break;
                        case 13: d.SetSteering(r.arg, -0.3, 0.8); break;
                    }
                }
                csv << 1 << ',' << c << ',' << axles << ',' << delay << ',' << r.action << ',' << r.count << ','
                    << r.arg << ',' << d.GetActiveAxle() << ',' << d.GetLeft() << ',' << d.GetRight();
                Numbers(d, axles, time);
            }
            c++;
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/drivers.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/drivers"
"$out/drivers" "$out/cpp.csv" "$repo/data" "$repo/rust/tests/suspension_rig_steering.dat"
