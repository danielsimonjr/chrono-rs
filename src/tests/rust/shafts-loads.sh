#!/usr/bin/env bash
# Usage: bash src/tests/rust/shafts-loads.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv, one ComputeQ evaluation per row of 15 fields:
# kind (0 ChShaftsTorsionSpringDamper, 1 ChShaftsElasticGear), stiffness, damping, rest phase, Ra, ratio (Ra and
# ratio 0 for kind 0), rot1, rot2, rot1_dt, rot2_dt, GetTorque (kind 0) or GetContactForce (kind 1), Q1, Q2,
# GetGearRadius1, GetGearRadius2 (0 for kind 0). Kind 2 rows check SetTransmissionRatioFromRadii: Ra, Rb, internal,
# then GetTransmissionRatio, GetGearRadius1, GetGearRadius2, padded with zeros. The kind 3 row has the kind 1
# columns for a zero ratio: C++ divides by it.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/loads.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/physics/ChShaft.h"
#include "chrono/physics/ChShaftsLoads.h"

using namespace chrono;

// ComputeQ is protected; Update would also run the numerical Jacobian, which re-evaluates Q at perturbed states.
struct Spring : ChShaftsTorsionSpringDamper {
    using ChShaftsTorsionSpringDamper::ChShaftsTorsionSpringDamper;
    using ChShaftsTorsionSpringDamper::ComputeQ;
};
struct Gear : ChShaftsElasticGear {
    using ChShaftsElasticGear::ChShaftsElasticGear;
    using ChShaftsElasticGear::ComputeQ;
};

struct State {
    double rot1, rot2, w1, w2;
};

int main() {
    std::cout << std::setprecision(17);
    auto s1 = std::make_shared<ChShaft>(), s2 = std::make_shared<ChShaft>();
    const std::vector<State> states{{0, 0, 0, 0},          {0.3, -0.2, 1.5, -2.5}, {-7.25, 12.5, -0.4, 0.4},
                                    {1e-9, 0, 0, 3e-7},    {25.1, 24.9, 100, 99},  {-0.01, 0.02, 0, 0},
                                    {0, 0, -3.25, 1.75}};
    auto print = [](std::initializer_list<double> values) {
        bool first = true;
        for (double v : values) {
            std::cout << (first ? "" : ",") << v;
            first = false;
        }
        std::cout << '\n';
    };
    struct SpringCase {
        double k, d, rest;
    };
    for (auto c : std::vector<SpringCase>{{1500, 12.5, 0}, {0.75, 0, 0.4}, {0, 3.5, -1.2}, {2e7, 1e3, 1e-3}}) {
        Spring spring(s1, s2, c.k, c.d);
        if (c.rest != 0)
            spring.SetRestPhase(c.rest);
        for (auto s : states) {
            s1->SetPos(s.rot1), s2->SetPos(s.rot2), s1->SetPosDt(s.w1), s2->SetPosDt(s.w2);
            spring.ComputeQ(nullptr, nullptr);
            print({0, c.k, c.d, spring.GetRestPhase(), 0, 0, s.rot1, s.rot2, s.w1, s.w2, spring.GetTorque(),
                   spring.load_Q(0), spring.load_Q(1), 0, 0});
        }
    }
    struct GearCase {
        double k, d, rest, Ra, ratio;
        bool set;
    };
    for (auto c : std::vector<GearCase>{{1e6, 50, 0, 0.1, -1, false},
                                        {2.5e5, 0, 0.2, 0.05, -2.5, true},
                                        {3e4, 7.5, -0.3, 0.2, 0.4, true},
                                        {1e8, 1e3, 0, 0.035, 3, false}}) {
        Gear gear(s1, s2, c.k, c.d, c.set ? 1 : c.Ra, c.set ? 1 : c.ratio);
        if (c.set)
            gear.SetTransmissionRatioAndRadiusA(c.ratio, c.Ra);
        gear.SetRestPhase(c.rest);
        for (auto s : states) {
            s1->SetPos(s.rot1), s2->SetPos(s.rot2), s1->SetPosDt(s.w1), s2->SetPosDt(s.w2);
            gear.ComputeQ(nullptr, nullptr);
            print({1, c.k, c.d, gear.GetRestPhase(), c.Ra, gear.GetTransmissionRatio(), s.rot1, s.rot2, s.w1, s.w2,
                   gear.GetContactForce(), gear.load_Q(0), gear.load_Q(1), gear.GetGearRadius1(),
                   gear.GetGearRadius2()});
        }
    }
    // The default ratio -1, then SetTransmissionRatioFromRadii for external and internal gears.
    Gear gear(s1, s2, 1, 0, 0.25);
    print({2, 0.25, 0, 0, gear.GetTransmissionRatio(), gear.GetGearRadius1(), gear.GetGearRadius2(), 0, 0, 0, 0, 0,
           0, 0, 0});
    for (auto [ra, rb, internal] : std::vector<std::tuple<double, double, bool>>{
             {0.1, 0.3, false}, {0.1, 0.3, true}, {-0.2, 0.05, false}, {0.4, -0.1, true}}) {
        gear.SetTransmissionRatioFromRadii(ra, rb, internal);
        print({2, ra, rb, double(internal), gear.GetTransmissionRatio(), gear.GetGearRadius1(),
               gear.GetGearRadius2(), 0, 0, 0, 0, 0, 0, 0, 0});
    }
    // Ratio zero: 1 / m_ratio is infinite (no check in C++).
    Gear zero(s1, s2, 1e5, 10, 0.1, 0);
    s1->SetPos(0.1), s2->SetPos(0.2), s1->SetPosDt(0), s2->SetPosDt(0);
    zero.ComputeQ(nullptr, nullptr);
    print({3, 1e5, 10, 0, 0.1, 0, 0.1, 0.2, 0, 0, zero.GetContactForce(), zero.load_Q(0), zero.load_Q(1),
           zero.GetGearRadius1(), zero.GetGearRadius2()});
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/loads.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/loads"
"$out/loads" > "$out/cpp.csv"
