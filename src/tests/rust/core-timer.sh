#!/usr/bin/env bash
# Usage: bash core-timer.sh BUILD OUT. Substitute only the clock in ChTimer.h
# to make elapsed durations reproducible. Spin uses the unmodified header.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide an output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
mkdir -p "$out/chrono/core"
sed 's/std::chrono::high_resolution_clock/Clock/g' \
    "$root/src/chrono/core/ChTimer.h" > "$out/chrono/core/ChTimer.h"
cat > "$out/timer.cpp" <<'CPP'
#include <chrono>
#include <iomanip>
#include <iostream>
struct Clock {
    using time_point = std::chrono::time_point<Clock, std::chrono::nanoseconds>;
    static inline long long ns = 0;
    static inline long long increment = 0;
    static time_point now() {
        auto t = time_point(std::chrono::nanoseconds(ns));
        ns += increment;
        return t;
    }
};
#include "chrono/core/ChRealtimeStep.h"

int main() {
    chrono::ChRealtimeStepTimer timer;
    std::cout << std::setprecision(17);
    auto sample = [&](int op, long long ns, double step=0.) {
        Clock::ns = ns;
        switch (op) {
            case 1: timer.start(); break;
            case 2: timer.start(true); break;
            case 3: timer.stop(); break;
            case 4: timer.reset(); break;
            case 5:
                Clock::increment = 1000000;
                timer.Spin(step);
                Clock::increment = 0;
                break;
        }
        std::cout << op << ',' << ns << ',' << step << ',' << Clock::ns << ','
                  << timer.GetTimeSeconds() << ',' << timer.GetTimeMilliseconds() << ','
                  << timer.GetTimeMicroseconds() << ',' << timer() << '\n';
    };
    sample(0,0);
    sample(0,999);
    sample(0,1999999);
    sample(3,2359999);
    sample(3,3000000);
    sample(1,3000001);
    sample(0,4123456);
    sample(3,4999999);
    sample(1,5000000);
    sample(4,6000000);
    sample(0,6500000);
    sample(1,8000000);
    sample(3,8888888);
    sample(4,9000000);
    sample(2,9123456);
    sample(3,10000000);
    sample(2,12500000);
    sample(5,13500000,.003);
    sample(5,30000000,.001);
    sample(5,40000000,0.);
    sample(3,2345678999);
    sample(0,3000000000);
}
CPP
"${CXX:-$compiler}" -std=c++17 -I"$out" -I"$root/src" "$out/timer.cpp" -o "$out/timer"
"$out/timer" > "$out/cpp.csv"
