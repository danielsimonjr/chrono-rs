#!/usr/bin/env bash
# Usage: bash utils-benchmark.sh BUILD OUT
# Writes OUT/utils-benchmark.csv from the real chrono/utils/ChBenchmark.h, 17 digits, no header. A small stand-in for
# benchmark.h runs the registered cases, and the system of the test returns fixed times, so the output repeats.
#   0,step,times[10]       the times (s) that the system reports after this step of a test: step, advance, Jacobian,
#                          solver setup, solver solve, collision, broad phase, narrow phase, setup, update
#   1,counter,bytes...     the name of a counter of Report, in the order of the calls
#   2,case,once,skip,steps,iterations,repetitions   CH_BM_SIMULATION_LOOP (once 0) or CH_BM_SIMULATION_ONCE (once 1)
#   3,case,repetition,steps of the test,tests made,counters[10]   after each repetition
#   4,call,steps of the test,sums[10]   the members m_timer_*: 0 of a new test, 1 after Simulate(3), 2 after
#                          Simulate(2), 3 after UpdateTimers, 4 after ResetTimers
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-benchmark.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
stub="$tmp/stub/chrono_thirdparty/googlebenchmark/include/benchmark"
mkdir -p "$stub"
cat > "$stub/benchmark.h" <<'CPP'
#pragma once
#include <string>
#include <utility>
#include <vector>
namespace benchmark {
// Keeps the order of the assignments.
struct Counters {
    std::vector<std::pair<std::string, double>> list;
    double& operator[](const std::string& name) {
        for (auto& c : list)
            if (c.first == name) return c.second;
        list.push_back({name, 0});
        return list.back().second;
    }
};
struct State {
    int left;
    Counters counters;
    bool KeepRunning() { return left-- > 0; }
};
struct Fixture {
    virtual ~Fixture() {}
    virtual void BenchmarkCase(State&) = 0;
};
enum TimeUnit { kMillisecond };
struct Case {
    Fixture* fixture;
    int iterations = 3, repetitions = 1;
    Case* Unit(TimeUnit) { return this; }
    Case* Iterations(int n) { iterations = n; return this; }
    Case* Repetitions(int n) { repetitions = n; return this; }
};
inline std::vector<Case*>& cases() { static std::vector<Case*> list; return list; }
inline Case* add(Fixture* f) { cases().push_back(new Case{f}); return cases().back(); }
}
#define BENCHMARK_DEFINE_F(Base, Method)                                                 \
    struct Base##_##Method : Base { void BenchmarkCase(::benchmark::State&) override; }; \
    void Base##_##Method::BenchmarkCase
#define BENCHMARK_REGISTER_F(Base, Method) \
    static ::benchmark::Case* registered_##Base##_##Method = ::benchmark::add(new Base##_##Method)
CPP
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/collision/bullet/ChCollisionSystemBullet.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/utils/ChBenchmark.h"
using namespace chrono;

double time_of(int phase, int step) { return 1e-3 * (phase + 1) / (step + 0.7 * phase + 0.3); }

struct System : ChSystemNSC {
    int steps = 0;
    System() { SetCollisionSystemType(ChCollisionSystem::Type::BULLET); }
    double GetTimerStep() const override { return time_of(0, steps); }
    double GetTimerAdvance() const override { return time_of(1, steps); }
    double GetTimerJacobian() const override { return time_of(2, steps); }
    double GetTimerLSsetup() const override { return time_of(3, steps); }
    double GetTimerLSsolve() const override { return time_of(4, steps); }
    double GetTimerCollision() const override { return time_of(5, steps); }
    double GetTimerSetup() const override { return time_of(8, steps); }
    double GetTimerUpdate() const override { return time_of(9, steps); }
    void step() {
        steps++;
        auto world = std::static_pointer_cast<ChCollisionSystemBullet>(collision_system)->bt_collision_world;
        world->timer_collision_broad.m_total = std::chrono::duration<double>(time_of(6, steps));
        world->timer_collision_narrow.m_total = std::chrono::duration<double>(time_of(7, steps));
    }
};
int made = 0;
struct Model : utils::ChBenchmarkTest {
    System system;
    static Model* last;
    Model() { made++; last = this; }
    void ExecuteStep() override { system.step(); }
    ChSystem* GetSystem() override { return &system; }
};
Model* Model::last = nullptr;

CH_BM_SIMULATION_LOOP(LoopHot, Model, 4, 3, 3)
CH_BM_SIMULATION_ONCE(Once, Model, 5, 6, 2)
CH_BM_SIMULATION_ONCE(OnceCold, Model, 0, 2, 1)

void sums(int call, Model& m) {
    std::cout << "4," << call << ',' << m.system.steps;
    for (double t : {m.m_timer_step, m.m_timer_advance, m.m_timer_jacobian, m.m_timer_ls_setup, m.m_timer_ls_solve,
                     m.m_timer_collision, m.m_timer_collision_broad, m.m_timer_collision_narrow, m.m_timer_setup, m.m_timer_update})
        std::cout << ',' << t;
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int s = 1; s <= 40; s++) {
        std::cout << "0," << s;
        for (int p = 0; p < 10; p++) std::cout << ',' << time_of(p, s);
        std::cout << '\n';
    }
    // Each case alone: its first repetition starts from the test that the constructor of the fixture made.
    const int settings[][3] = {{0, 4, 3}, {1, 5, 6}, {1, 0, 2}};
    bool named = false;
    Model* hot = Model::last;
    for (size_t c = 0; c < benchmark::cases().size(); c++) {
        auto& b = *benchmark::cases()[c];
        std::cout << "2," << c << ',' << settings[c][0] << ',' << settings[c][1] << ',' << settings[c][2] << ',' << b.iterations
                  << ',' << b.repetitions << '\n';
        made = c == 0 ? 1 : 0;
        for (int r = 0; r < b.repetitions; r++) {
            benchmark::State st{b.iterations};
            b.fixture->BenchmarkCase(st);
            if (!named) {
                named = true;
                for (size_t i = 0; i < st.counters.list.size(); i++) {
                    std::cout << "1," << i;
                    for (char x : st.counters.list[i].first) std::cout << ',' << (int)x;
                    std::cout << '\n';
                }
            }
            std::cout << "3," << c << ',' << r << ',' << (c == 0 ? hot : Model::last)->system.steps << ',' << made;
            for (auto& x : st.counters.list) std::cout << ',' << x.second;
            std::cout << '\n';
        }
    }
    Model m;
    sums(0, m);
    m.Simulate(3);
    sums(1, m);
    m.Simulate(2);
    sums(2, m);
    m.UpdateTimers();
    sums(3, m);
    m.ResetTimers();
    sums(4, m);
}
CPP
"$compiler" -std=c++17 -g0 -O0 -DNDEBUG -fno-access-control -I"$tmp/stub" -I"$root/src" -I"$build" -isystem "$eigen" \
    -I"$root/src/chrono/collision/bullet" "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core \
    -o "$tmp/reference"
"$tmp/reference" > "$out/utils-benchmark.csv"
