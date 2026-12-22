#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-actuation.sh BUILD OUT (shared Chrono_core and ChronoModels_robot)
# Headerless cpp.csv from the real ChRobotActuation: case, step, time, forced
# phase (-1 none), external flag, external actuation xyz, old phase and new
# phase of the callback (-1 when no change), phase after the call, three motor
# actuations. The data tables are also written to OUT as actuation-*.txt.
# defaults.csv (not a fixture) shows the constructor defaults of the C++ class.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/actuation.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
#include "chrono_models/robot/ChRobotActuation.h"

using namespace chrono;
using models::ChRobotActuation;

struct Recorder : ChRobotActuation::PhaseChangeCallback {
    int from = -1, to = -1;
    void OnPhaseChange(ChRobotActuation::Phase a, ChRobotActuation::Phase b) override {
        from = static_cast<int>(a);
        to = static_cast<int>(b);
    }
};

// Dyadic values: the text is exact in every language.
const std::string kStart =
    "0 0.5 -1 2\n0.25 0.75 -0.5 2.5\n0.5 1 -0.25 3\n1 1.5 0.5 3.5\n1.5 2 1.25 4\n";
const std::string kCycle =
    "0 2 1.25 4\n0.375 2.5 1 3.5\n0.75 3 0.5 3\n1.5 3.5 -0.25 2\n2.25 2 1.25 4\n";
const std::string kStop = "0 2 1.25 4\n0.5 0.5 -1 2\n";

void Write(const std::string& name, std::string text, bool final_newline) {
    if (!final_newline)
        text.pop_back();
    std::ofstream f(name, std::ios::binary);
    f << text;
}

struct Case {
    bool start, final_newline, repeat, driven;
    double pose, hold;
    int steps, force_step, force_phase;
};

int main() {
    std::cout << std::setprecision(17);
    Write("actuation-start.txt", kStart, true);
    Write("actuation-cycle.txt", kCycle, true);
    Write("actuation-stop.txt", kStop, true);
    Write("start-nonl.txt", kStart, false);
    Write("cycle-nonl.txt", kCycle, false);
    const std::vector<Case> cases = {
        {true, true, false, false, 0.5, 0.75, 160, -1, -1},   // 0 start then cycle, stops at table end
        {true, true, true, false, 0.5, 0.75, 192, -1, -1},    // 1 repeat
        {false, true, false, false, 0.25, 0.5, 128, -1, -1},  // 2 cycle only, newline
        {false, false, false, false, 0.25, 0.5, 128, -1, -1}, // 3 cycle only, no final newline
        {false, false, true, false, 0.25, 0.5, 160, -1, -1},  // 4 no final newline, repeat
        {false, true, true, false, 0.25, 0.5, 160, -1, -1},   // 5 newline, repeat
        {true, false, true, false, 0.5, 0.75, 192, -1, -1},   // 6 no final newline in both tables
        {true, true, true, true, 0.5, 0.75, 128, -1, -1},     // 7 external actuations
        {true, true, true, false, 0.5, 0.75, 160, 40, 3},     // 8 force Cycle during Start
        {true, true, true, false, 0.5, 0.75, 160, 60, 4},     // 9 force Stop
        {false, true, true, false, 0.25, 0.5, 160, 50, 1},    // 10 force Hold
        {false, true, true, false, 0.25, 0.5, 160, 70, 0},    // 11 force Pose
    };
    const double dt = 0.0625;
    for (size_t c = 0; c < cases.size(); ++c) {
        const Case& k = cases[c];
        const std::string s = k.final_newline ? "actuation-start.txt" : "start-nonl.txt";
        const std::string y = k.final_newline ? "actuation-cycle.txt" : "cycle-nonl.txt";
        ChRobotActuation act(3, k.start ? s : "", y, "actuation-stop.txt", k.repeat);
        Recorder rec;
        act.RegisterPhaseChangeCallback(&rec);
        act.SetTimeOffsets(k.pose, k.hold);
        act.SetDrivingMode(k.driven);
        for (int i = 0; i <= k.steps; ++i) {
            const double t = i * dt;
            int force = -1;
            if (i == k.force_step) {
                force = k.force_phase;
                act.SetPhase(static_cast<ChRobotActuation::Phase>(force));
            }
            double ext[3] = {0, 0, 0};
            if (k.driven) {
                ext[0] = i / 16.0;
                ext[1] = -i / 32.0;
                ext[2] = 1;
                act.SetActuation({ext[0], ext[1], ext[2]});
            }
            rec.from = rec.to = -1;
            act.Update(t);
            const auto& a = act.GetActuation();
            std::cout << c << ',' << i << ',' << t << ',' << force << ',' << k.driven << ',' << ext[0] << ',' << ext[1]
                      << ',' << ext[2] << ',' << rec.from << ',' << rec.to << ','
                      << (act.GetCurrentPhase() == "Pose" ? 0 : act.GetCurrentPhase() == "Hold" ? 1 : act.GetCurrentPhase() == "Start" ? 2 : act.GetCurrentPhase() == "Cycle" ? 3 : 4)
                      << ',' << a[0] << ',' << a[1] << ',' << a[2] << '\n';
        }
    }
    // Constructor defaults: the header documents 1 s of Pose and 1 s of Hold.
    std::ofstream d("defaults.csv");
    d << std::setprecision(17);
    ChRobotActuation def(3, "", "actuation-cycle.txt", "", false);
    for (int i = 0; i <= 48; ++i) {
        def.Update(i * dt);
        d << i * dt << ',' << def.GetCurrentPhase() << ',' << def.GetActuation()[0] << '\n';
    }
    // Pose time shorter than 1/35 of the update time: exp(tau) overflows.
    ChRobotActuation big(3, "", "actuation-cycle.txt", "", false);
    big.SetTimeOffsets(1e-3, 1.0);
    big.Update(1.0);
    d << "overflow," << big.GetCurrentPhase() << ',' << big.GetActuation()[0] << '\n';
    // Forced phases after the cycle table ended: time_1 == time_2.
    ChRobotActuation ended(3, "", "actuation-cycle.txt", "", false);
    ended.SetTimeOffsets(1.0, 1.0);
    for (double t : {1.0, 2.0, 3.0, 5.0})
        ended.Update(t);
    ended.SetPhase(ChRobotActuation::Phase::STOP);
    ended.Update(6.0);
    d << "stop," << ended.GetCurrentPhase() << ',' << ended.GetActuation()[0] << ',' << ended.GetActuation()[1] << '\n';
    ended.SetPhase(ChRobotActuation::Phase::START);
    ended.Update(7.0);
    ended.Update(7.5);
    d << "start," << ended.GetCurrentPhase() << ',' << ended.GetActuation()[0] << ',' << ended.GetActuation()[1] << '\n';
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$out/actuation.cpp" "$root/src/chrono_models/robot/ChRobotActuation.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/actuation"
"$out/actuation" > "$out/cpp.csv"
