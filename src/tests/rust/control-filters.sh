#!/usr/bin/env bash
# Usage: bash src/tests/rust/control-filters.sh BUILD OUT (shared Chrono_core)
# Replays the filters of src/chrono/utils/ChFilters.h.
# Headerless cpp.csv with 12 columns: kind, index, inputs u0..u3, outputs y0..y5.
# kind 1 ChFilterI, 2 ChFilterD, 3 ChFilterPT1, 4 ChFilterPD1, 5 ChFilterPDT1,
# 10 + n ChButterworthLowpass with n poles, 20 + n ChButterworthHighpass,
# 30 AV transition (3 arguments), 31 AV transition (4 arguments), 32 upward step,
# 33 Wk, 34 Wd, 35 Wf, 36 absorbed power, 37 ISO 2631-5 Wxy at 160 Hz,
# 40 running average (y0 mean, y1 standard deviation), 41 moving average
# (u1 half span), 50 second-order and 51 third-order motion filter,
# 60 ISO 2631-5 Wz, 70 and 71 the vibration seat logger, 80 to 82 the shock logger.
# Before the span of 5 is full, ChRunningAverage includes unfilled zeros in the
# standard deviation, and after Reset it keeps its old values. The rows of kind 40
# with index 0 to 3 and 40 to 43 therefore hold values that the Rust port does not
# reproduce, and the test skips them. The means of the first run are exact.
# ChFilters.cpp is compiled into the generator and fused multiply-add is off, so every sum rounds
# once per operation as in the Rust port. A build that links the filter classes from the shared
# library failed with heap corruption in this shell, and a fused build moves the motion filter
# acceleration by 8e-11.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Eigen sizes aligned allocations from the instruction set. The generator must use the flags of
# the Chrono build, or the heap fails when Chrono memory is freed here. Override when they differ.
abi=${CH_REF_ABI_FLAGS:--march=native -DEIGEN_DONT_PARALLELIZE -D_ENABLE_EXTENDED_ALIGNED_STORAGE}
cat > "$out/filters.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/utils/ChConstants.h"
#include "chrono/utils/ChFilters.h"

using namespace chrono;
using namespace chrono::utils;

static void Row(int kind, int i, double u0, double u1, double u2, double u3, double y0, double y1 = 0, double y2 = 0, double y3 = 0,
                double y4 = 0, double y5 = 0) {
    std::cout << kind << ',' << i << ',' << u0 << ',' << u1 << ',' << u2 << ',' << u3 << ',' << y0 << ',' << y1 << ',' << y2 << ','
              << y3 << ',' << y4 << ',' << y5 << '\n';
}

static double Signal(int i, double step) {
    const double t = i * step;
    return std::sin(CH_2PI * 7 * t) + .5 * std::sin(CH_2PI * 31 * t + 1) + (i >= 100 ? 1 : 0) - (i >= 220 ? 2.5 : 0);
}

template <class F>
static void Series(int kind, F& f, double step, int n, int reset_at) {
    for (int i = 0; i < n; i++) {
        if (i == reset_at) f.Reset();
        const double u = Signal(i, step);
        Row(kind, i, u, 0, 0, 0, f.Filter(u));
    }
}

int main() {
    std::cout << std::setprecision(17);
    const double step = .002;
    const int n = 300;

    ChFilterI integral(step, 1.7);
    Series(1, integral, step, n, 150);
    ChFilterD derivative(step, .3);
    Series(2, derivative, step, n, 150);
    ChFilterPT1 lag(step, .05, 2);
    Series(3, lag, step, n, 150);
    ChFilterPD1 pd(step, .2, 1.5);
    Series(4, pd, step, n, 150);
    ChFilterPDT1 pdt(step, .3, .15, .4);
    Series(5, pdt, step, n, 150);

    for (unsigned poles = 1; poles <= 6; poles++) {
        ChButterworthLowpass lp(poles, step, 12);
        Series(10 + poles, lp, step, n, 150);
        ChButterworthHighpass hp(poles, step, 12);
        Series(20 + poles, hp, step, n, 150);
    }

    ChISO2631_1_AVTransition avt3(step, 2.0, .63);
    Series(30, avt3, step, n, 150);
    ChISO2631_1_AVTransition avt4(step, 1.5, 2.5, .7);
    Series(31, avt4, step, n, 150);
    ChISO2631_1_UpwardStep up(step, 2.37, 3.35, .91, .91);
    Series(32, up, step, n, 150);
    ChISO2631_1_Wk wk(step);
    Series(33, wk, step, n, 150);
    ChISO2631_1_Wd wd(step);
    Series(34, wd, step, n, 150);
    ChISO2631_1_Wf wf(step);
    Series(35, wf, step, n, 150);
    ChAbsorbedPowerVertical power(step);
    Series(36, power, step, n, 150);
    ChISO2631_5_Wxy wxy;
    Series(37, wxy, 1. / 160, n, 150);

    // Running average. Standard deviations are exact once the span of 5 is full.
    {
        ChRunningAverage avg(5);
        for (int i = 0; i < 40; i++) {
            const double u = Signal(i, step) * 3;
            const double mean = avg.Add(u);
            Row(40, i, u, 0, 0, 0, mean, avg.GetStdDev());
        }
        avg.Reset();
        for (int i = 40; i < 70; i++) {
            const double u = Signal(i, step) * 3;
            const double mean = avg.Add(u);
            // After Reset the means include old values until five new ones are stored.
            Row(40, i, u, 0, 0, 0, mean, avg.GetStdDev());
        }
    }

    // Centered moving average. Half spans stay below half the data length.
    {
        const int np = 50;
        ChVectorDynamic<> data(np);
        for (int i = 0; i < np; i++) data[i] = Signal(i * 5, step);
        for (int half : {0, 1, 3, 10}) {
            ChMovingAverage avg(data, half);
            for (int i = 0; i < np; i++) Row(41, i, data[i], half, 0, 0, avg.Get(i));
        }
    }

    // Motion filters follow a step, then a ramp.
    {
        ChMotionFilterSecondOrder second(2, 4, step);
        ChMotionFilterThirdOrder third(2, 4, 20, step);
        for (int i = 0; i < 1500; i++) {
            const double t = i * step;
            const double pos = i < 700 ? 1.0 : 1.0 + .5 * (t - 1.4);
            const double vel = i < 700 ? 0.0 : .5;
            second.Filter(pos, vel);
            Row(50, i, pos, vel, 0, 0, second.GetFilteredPos(), second.GetFilteredVel(), second.GetFilteredAcc());
            third.Filter(pos, vel, 0);
            Row(51, i, pos, vel, 0, 0, third.GetFilteredPos(), third.GetFilteredVel(), third.GetFilteredAcc(), third.GetFilteredJerk());
        }
    }

    // ISO 2631-5 vertical weighting of a 160 Hz series.
    {
        ChISO2631_5_Wz wz;
        std::vector<double> in, y;
        for (int i = 0; i < 300; i++) in.push_back(15 * std::sin(.05 * i) + (i > 150 ? 20 * std::exp(-.02 * (i - 150)) : 0));
        wz.Filter(in, y);
        for (int i = 0; i < 300; i++) Row(60, i, in[i], 0, 0, 0, y[i]);
    }

    // Vibration seat logger at 1 kHz, metrics every 100 samples.
    {
        ChISO2631_Vibration_SeatCushionLogger log(.001);
        for (int i = 0; i < 2500; i++) {
            const double t = i * .001;
            const double speed = 8 + .001 * i;
            const double ax = 2 * std::sin(CH_2PI * 4 * t), ay = 1.5 * std::sin(CH_2PI * 9 * t + .3);
            const double az = 3 * std::sin(CH_2PI * 6 * t) + .5 * std::sin(CH_2PI * 40 * t);
            log.AddData(speed, ax, ay, az);
            const bool check = (i + 1) % 100 == 0;
            if (check) {
                Row(70, i, speed, ax, ay, az, log.GetInputRMS_X(), log.GetInputRMS_Y(), log.GetInputRMS_Z(), log.GetAW_X(), log.GetAW_Y(), log.GetAW_Z());
                // The crest factor and the severity are 0 divided by 0 while the start ramp holds
                // the input at zero. The table keeps finite values only; the Rust port returns 0
                // there, and a unit test covers it.
                const double crest = log.GetCrestFactor(), severity = log.GetSeverityVDV();
                if (std::isfinite(crest) && std::isfinite(severity))
                    Row(71, i, speed, ax, ay, az, log.GetAW_V(), crest, log.GetVDV(), log.GetAVGSpeed(), severity,
                        log.GetAbsorbedPowerVertical());
            } else {
                Row(70, i, speed, ax, ay, az, 0);
            }
        }
    }

    // Shock logger at 500 Hz with an impact.
    {
        ChISO2631_Shock_SeatCushionLogger log(.002);
        for (int i = 0; i < 1500; i++) {
            const double t = i * .002;
            const double a = 40 * std::exp(-std::pow((t - 1.5) / .05, 2));
            const double ax = .3 * a, ay = -.2 * a, az = 9.81 + a;
            log.AddData(ax, ay, az);
            Row(80, i, ax, ay, az, 0, 0);
        }
        // GetSe and GetLegacyAz are called once, because the C++ legacy filter keeps its state.
        const double se = log.GetSe();
        const double az = log.GetLegacyAz();
        Row(81, 0, 0, 0, 0, 0, se, az);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCH_API_COMPILE -ffp-contract=off $abi -ffunction-sections -fdata-sections -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/filters.cpp" "$root/src/chrono/utils/ChFilters.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/filters"
"$out/filters" > "$out/cpp.csv"
