#!/usr/bin/env bash
# Usage: bash src/tests/rust/loads-node.sh BUILD OUT (shared Chrono_core)
# Headerless cpp.csv of 32 fields: kind (0 ChLoadNodeXYZNodeXYZSpring, 1 ChLoadNodeXYZNodeXYZBushing,
# 2 ChLoadNodeXYZForceAbs), twelve parameters, node A position, node B position, node A velocity, node B
# velocity, time, then the loads on A and B (kind 2: GetForce after Update(time), and zeros).
# Spring parameters: K, R, d0. Bushing: per axis the law (0 ChFunctionConst(a), 1 ChFunctionRamp(a, b),
# 2 ChFunctionSine(a, b)) with a and b, then the damping xyz. ForceAbs: base force xyz, then the modulation
# (0 const(c0), 1 ramp(c0, c1), 2 sine(c0, c1, c2, c3), 3 sine step(c0, c1, c2, c3)) and c0..c3. The last
# five rows use a reversed sine step, which the port rejects.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/node.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#include "chrono/fea/ChNodeFEAxyz.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono/physics/ChLoadsNodeXYZ.h"

using namespace chrono;

struct Spring : ChLoadNodeXYZNodeXYZSpring {
    using ChLoadNodeXYZNodeXYZSpring::ChLoadNodeXYZNodeXYZSpring;
    using ChLoadNodeXYZNodeXYZSpring::ComputeQ;
};
struct Bushing : ChLoadNodeXYZNodeXYZBushing {
    using ChLoadNodeXYZNodeXYZBushing::ChLoadNodeXYZNodeXYZBushing;
    using ChLoadNodeXYZNodeXYZBushing::ComputeQ;
};
struct ForceAbs : ChLoadNodeXYZForceAbs {
    using ChLoadNodeXYZForceAbs::ChLoadNodeXYZForceAbs;
    using ChLoadNodeXYZForceAbs::Update;
};
struct Motion {
    ChVector3d pa, pb, va, vb;
};

static std::shared_ptr<ChFunction> Law(int type, double a, double b) {
    if (type == 0)
        return chrono_types::make_shared<ChFunctionConst>(a);
    if (type == 1)
        return chrono_types::make_shared<ChFunctionRamp>(a, b);
    return chrono_types::make_shared<ChFunctionSine>(a, b);
}

static void Row(int kind, const std::array<double, 12>& p, const Motion& m, double t, const ChVector3d& qa,
                const ChVector3d& qb) {
    std::cout << kind;
    for (double x : p)
        std::cout << ',' << x;
    auto put = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    put(m.pa), put(m.pb), put(m.va), put(m.vb);
    std::cout << ',' << t;
    put(qa), put(qb);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    auto a = chrono_types::make_shared<fea::ChNodeFEAxyz>(), b = chrono_types::make_shared<fea::ChNodeFEAxyz>();
    const std::vector<Motion> motions{
        {{1, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},
        {{0.3, -1.2, 2.5}, {-0.1, 0.4, 0.5}, {1.5, 0.25, -3}, {-0.5, 2, 0.125}},
        {{2, 2, 2}, {2, 2, 2}, {0.1, 0.2, 0.3}, {0, 0, 0}},  // coincident nodes
        {{1e-160, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}},   // below the smallest normal length
        {{-7, 3.5, 0.01}, {4, -2, 1}, {0, 0, 0}, {10, -20, 5}},
        {{0, 0, 0.75}, {0, 0, -0.25}, {0, 0, 1}, {0, 0, -1}},  // at rest length 1, separating
    };
    auto put = [&](const Motion& m) {
        a->SetPos(m.pa), b->SetPos(m.pb), a->SetPosDt(m.va), b->SetPosDt(m.vb);
    };
    for (auto [k, r, d0] : std::vector<std::array<double, 3>>{{1500, 12.5, 1}, {0, 3, 0}, {2e6, 0, 0.25}, {7.5, 0, 0}}) {
        Spring spring(a, b, k, r, d0);
        for (const auto& m : motions) {
            put(m);
            spring.ComputeQ(nullptr, nullptr);
            Row(0, {k, r, d0}, m, 0, ChVector3d(spring.load_Q.segment(0, 3)), ChVector3d(spring.load_Q.segment(3, 3)));
        }
    }
    const std::vector<std::array<double, 12>> bushings{
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},                      // the defaults
        {1, 0, -2000, 1, 5, -500, 0, 3, 0, 40, 10, 0},             // ramps and a constant
        {2, 50, 0.5, 2, -20, 2, 1, 0.5, -100, 0, 7.5, 1e3}};       // sines and a ramp
    for (const auto& p : bushings) {
        Bushing bushing(a, b);
        if (p != bushings[0]) {
            bushing.SetFunctionForceX(Law(int(p[0]), p[1], p[2]));
            bushing.SetFunctionForceY(Law(int(p[3]), p[4], p[5]));
            bushing.SetFunctionForceZ(Law(int(p[6]), p[7], p[8]));
            bushing.SetDamping(ChVector3d(p[9], p[10], p[11]));
        }
        for (const auto& m : motions) {
            put(m);
            bushing.ComputeQ(nullptr, nullptr);
            Row(1, p, m, 0, ChVector3d(bushing.load_Q.segment(0, 3)), ChVector3d(bushing.load_Q.segment(3, 3)));
        }
    }
    const std::vector<std::array<double, 12>> forces{
        {1, -2, 3, 0, 2.5, 0, 0, 0, 0, 0, 0, 0}, {0.5, 0, -1, 1, 0.25, -0.75, 0, 0, 0, 0, 0, 0},
        {3, 3, -1, 2, 2, 1.5, 0.3, 0.1, 0, 0, 0, 0}, {-4, 1, 0, 3, 0.5, 2, 2, -1, 0, 0, 0, 0},
        {-4, 1, 0, 3, 0.5, 2, -1, 3, 0, 0, 0, 0}};  // a reversed step (x2 < x1): a jump at 0.5 in C++
    for (const auto& p : forces) {
        auto load = chrono_types::make_shared<ForceAbs>(a, ChVector3d(p[0], p[1], p[2]));
        std::shared_ptr<ChFunction> f;
        switch (int(p[3])) {
            case 0: f = chrono_types::make_shared<ChFunctionConst>(p[4]); break;
            case 1: f = chrono_types::make_shared<ChFunctionRamp>(p[4], p[5]); break;
            case 2: f = chrono_types::make_shared<ChFunctionSine>(p[4], p[5], p[6], p[7]); break;
            default: f = chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(p[4], p[5]), ChVector2d(p[6], p[7]));
        }
        load->SetModulationFunction(f);
        for (double t : {0., 0.3, 1.25, 2.75, -0.5}) {
            load->Update(t, UpdateFlags::UPDATE_ALL_NO_VISUAL);
            Row(2, p, motions[0], t, load->GetForce(), VNULL);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/node.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/node"
"$out/node" > "$out/cpp.csv"
