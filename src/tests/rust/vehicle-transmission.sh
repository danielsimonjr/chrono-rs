#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-transmission.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv: the gear state machine of ChTransmission, ChAutomaticTransmission
# and ChManualTransmission. One row per operation: type (0 automatic, 1 manual), case,
# step, operation (0 constructed, 1 Initialize, 2 SetGear, 3 ShiftUp, 4 ShiftDown,
# 5 SetDriveMode, 6 SetShiftMode), argument, current gear, current gear ratio, maximum
# gear, OnGearShift count, OnNeutralShift count, drive mode (0 forward, 1 neutral,
# 2 reverse; -1 manual), shift mode (0 automatic, 1 manual; -1 manual).
# SetGear outside -1..max gear runs without the assertions (NDEBUG), as compiled.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/transmission.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono_vehicle/ChTransmission.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Gears {
    std::vector<double> fwd;
    double rev;
};

#define COMMON                                                                    \
    Gears gears;                                                                  \
    int shifts = 0, neutral = 0;                                                  \
    std::string GetTemplateName() const override { return "Test"; }               \
    double GetOutputDriveshaftTorque() const override { return 0; }               \
    double GetOutputMotorshaftSpeed() const override { return 0; }                \
    void Synchronize(double, const DriverInputs&, double, double) override {}     \
    void SetGearRatios(std::vector<double>& fwd, double& rev) override {          \
        fwd = gears.fwd;                                                          \
        rev = gears.rev;                                                          \
    }                                                                             \
    void OnGearShift() override { ++shifts; }                                     \
    void OnNeutralShift() override { ++neutral; }                                 \
    double Ratio() const { return m_current_gear_ratio; }                         \
    void Init() { Initialize(nullptr); }

struct Automatic : public ChAutomaticTransmission {
    Automatic(const Gears& g) : ChAutomaticTransmission("auto") { gears = g; }
    COMMON
    bool HasTorqueConverter() const override { return false; }
    double GetTorqueConverterSlippage() const override { return 0; }
    double GetTorqueConverterInputTorque() const override { return 0; }
    double GetTorqueConverterOutputTorque() const override { return 0; }
    double GetTorqueConverterOutputSpeed() const override { return 0; }
};

struct Manual : public ChManualTransmission {
    Manual(const Gears& g) : ChManualTransmission("manual") { gears = g; }
    COMMON
    bool HasClutch() const override { return false; }
};

template <class T>
void Row(int type, int c, int step, int op, int arg, T& t, int drive, int shift) {
    std::cout << type << ',' << c << ',' << step << ',' << op << ',' << arg << ',' << t.GetCurrentGear() << ','
              << t.Ratio() << ',' << t.GetMaxGear() << ',' << t.shifts << ',' << t.neutral << ',' << drive << ','
              << shift << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    // Operations: {op, arg}.
    const std::vector<std::vector<std::pair<int, int>>> automatic_ops = {
        {{1, 0}, {3, 0}, {4, 0}, {6, 1}, {3, 0}, {3, 0}, {3, 0}, {4, 0}, {4, 0}, {4, 0}, {4, 0}, {2, 3}, {2, 3},
         {5, 0}, {5, 2}, {3, 0}, {4, 0}, {2, 2}, {5, 2}, {5, 1}, {3, 0}, {5, 0}, {2, 0}, {2, -1}, {6, 0}, {3, 0},
         {5, 1}, {5, 0}, {2, 5}, {2, -3}, {2, 1}},
        {{1, 0}, {6, 1}, {3, 0}, {4, 0}, {5, 2}, {5, 0}, {2, 0}, {2, 1}, {2, 1}},
        {{1, 0}, {5, 2}, {5, 1}, {5, 2}, {5, 0}, {6, 1}, {3, 0}, {3, 0}, {4, 0}},
    };
    const std::vector<Gears> automatic_gears = {{{0.2, 0.4, 0.8}, 0.1}, {{0.5}, -0.3}, {{0.3, 0.6}, 0}};
    for (int c = 0; c < 3; ++c) {
        Automatic t(automatic_gears[c]);
        auto modes = [&]() { return std::make_pair((int)t.GetDriveMode(), (int)t.GetShiftMode()); };
        Row(0, c, 0, 0, 0, t, modes().first, modes().second);
        int step = 1;
        for (auto [op, arg] : automatic_ops[c]) {
            switch (op) {
                case 1: t.Init(); break;
                case 2: t.SetGear(arg); break;
                case 3: t.ShiftUp(); break;
                case 4: t.ShiftDown(); break;
                case 5: t.SetDriveMode((ChAutomaticTransmission::DriveMode)arg); break;
                case 6: t.SetShiftMode((ChAutomaticTransmission::ShiftMode)arg); break;
            }
            Row(0, c, step++, op, arg, t, modes().first, modes().second);
        }
    }
    const std::vector<std::vector<std::pair<int, int>>> manual_ops = {
        {{1, 0}, {3, 0}, {3, 0}, {3, 0}, {3, 0}, {3, 0}, {4, 0}, {4, 0}, {4, 0}, {4, 0}, {4, 0}, {4, 0}, {4, 0},
         {3, 0}, {3, 0}, {2, 3}, {2, 3}, {2, 0}, {2, -1}, {3, 0}, {2, 6}, {2, -2}, {2, 4}},
        {{1, 0}, {3, 0}, {4, 0}, {4, 0}, {4, 0}, {3, 0}, {3, 0}, {3, 0}},
    };
    const std::vector<Gears> manual_gears = {{{0.3, 0.5, 0.7, 1.0}, -0.2}, {{0.25}, 0.15}};
    for (int c = 0; c < 2; ++c) {
        Manual t(manual_gears[c]);
        Row(1, c, 0, 0, 0, t, -1, -1);
        int step = 1;
        for (auto [op, arg] : manual_ops[c]) {
            switch (op) {
                case 1: t.Init(); break;
                case 2: t.SetGear(arg); break;
                case 3: t.ShiftUp(); break;
                case 4: t.ShiftDown(); break;
            }
            Row(1, c, step++, op, arg, t, -1, -1);
        }
    }
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/transmission.cpp" \
    "$root/src/chrono_vehicle/ChTransmission.cpp" "$root/src/chrono_vehicle/ChPart.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/transmission"
"$out/transmission" > "$out/cpp.csv"
