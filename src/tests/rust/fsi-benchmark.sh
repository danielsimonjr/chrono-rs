#!/usr/bin/env bash
# bash fsi-benchmark.sh BUILD OUT   (shared Chrono_core build)
# The REAL ChFsiBenchmarkTest and ChFsiBenchmarkFixture (src/chrono_fsi/ChFsiBenchmark.h, with ChBenchmark.h) on the real
# ChFsiSystem.cpp, ChFsiInterface.cpp and ChFsiFluidSystem.cpp with a stub fluid and one body. The header needs the
# Google benchmark library, a git submodule; the four names that it uses (State with its counters and KeepRunning,
# Fixture, BENCHMARK_DEFINE_F, BENCHMARK_REGISTER_F) are declared here instead, so that each registered benchmark runs a given
# number of iterations. The clock is scripted: clock_gettime, which std::chrono reads, returns a counter that only the
# stub fluid, the exchanges and the multibody step move, by lengths that differ from step to step.
# Rows (no header), all scheme SEQUENTIAL with one sub-step per phase:
#   1, case, step, states, fluid, forces, multibody (the scripted lengths, ns), GetTimerStep, GetTimerCFD, GetTimerMBD,
#      GetTimerFSI (s) after each ExecuteStep, the hot start included
#   2, case, batch, steps so far, m_timer_step, m_timer_CFD, m_timer_MBS (s) after Simulate (batch -1: the hot start)
#   3, case, Step_Total, CFD_Total, MBS_Total (ms) of Report
# Cases: 0 CH_FSI_BM_SIMULATION_LOOP with 3 steps of hot start and 3 batches of 4 steps; 1 CH_FSI_BM_SIMULATION_ONCE with
# Reset(2) and one batch of 5 steps; 2 the loop without hot start, 2 batches of 1 step.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
shim="$tmp/chrono_thirdparty/googlebenchmark/include/benchmark"
mkdir -p "$shim"
cat > "$shim/benchmark.h" <<'CPP'
#pragma once
#include <functional>
#include <map>
#include <string>
#include <vector>
namespace benchmark {
enum TimeUnit { kMillisecond };
class State {
  public:
    explicit State(int n) : left(n) {}
    bool KeepRunning() { return left-- > 0; }
    std::map<std::string, double> counters;
    int left;
};
class Fixture {
  public:
    virtual ~Fixture() {}
    virtual void BenchmarkCase(State&) = 0;
};
struct Entry {
    std::function<Fixture*()> make;
    int iterations = 0;
    Entry* Unit(TimeUnit) { return this; }
    Entry* Iterations(int n) { iterations = n; return this; }
    Entry* Repetitions(int) { return this; }
};
inline std::vector<Entry*>& registry() { static std::vector<Entry*> r; return r; }
inline Entry* add(std::function<Fixture*()> make) { registry().push_back(new Entry{make}); return registry().back(); }
}  // namespace benchmark
#define BENCHMARK_DEFINE_F(BASE, METHOD) \
    struct BASE##_##METHOD : public BASE { void BenchmarkCase(benchmark::State& st) override; }; \
    void BASE##_##METHOD::BenchmarkCase
#define BENCHMARK_REGISTER_F(BASE, METHOD) \
    static benchmark::Entry* BASE##_##METHOD##_entry = benchmark::add([] { return new BASE##_##METHOD; })
CPP
cat > "$tmp/main.cpp" <<'CPP'
#include <time.h>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_fsi/ChFsiBenchmark.h"
#include "chrono_fsi/ChFsiInterface.h"
using namespace chrono;
using namespace chrono::fsi;

static long long now_ns = 1000000000;
extern "C" int clock_gettime(clockid_t, struct timespec* t) noexcept {
    t->tv_sec = now_ns / 1000000000;
    t->tv_nsec = now_ns % 1000000000;
    return 0;
}
static std::ofstream out;
static int id = 0, calls = 0, batch = 0;
static long long part[4];  // the lengths of the running step

class StubFluid : public ChFsiFluidSystem {
  public:
    size_t n = 0;
    virtual void SetGravitationalAcceleration(const ChVector3d&) override {}
    virtual void OnDoStepDynamics(double, double) override { now_ns += part[1]; }
    virtual void OnExchangeSolidForces() override { now_ns += part[2]; }
    virtual void OnExchangeSolidStates() override { now_ns += part[0]; }
    virtual void LoadSolidStates(const std::vector<FsiBodyState>&) override {}
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b) override { b.assign(n, FsiBodyForce()); }
    virtual void LoadSolidStates(const std::vector<FsiBodyState>&, const std::vector<FsiMeshState>&, const std::vector<FsiMeshState>&) override {}
    virtual void StoreSolidForces(std::vector<FsiBodyForce>& b, std::vector<FsiMeshForce>&, std::vector<FsiMeshForce>&) override { b.assign(n, FsiBodyForce()); }
    virtual void Initialize(const std::vector<FsiBodyState>& b) override { n = b.size(); m_is_initialized = true; }
    virtual void Initialize(const std::vector<FsiBodyState>& b, const std::vector<FsiMeshState>&, const std::vector<FsiMeshState>&) override { Initialize(b); }
};
class TestFsi : public ChFsiSystem {
  public:
    TestFsi(ChSystem* mbs, ChFsiFluidSystem* cfd) : ChFsiSystem(mbs, cfd) {
        m_fsi_interface = chrono_types::make_shared<ChFsiInterfaceGeneric>(mbs, cfd);
        SetCouplingScheme(CouplingScheme::SEQUENTIAL);
    }
};
struct TickSystem : public ChSystemNSC {
    // AdvanceDynamics calls it once, under its step timer.
    void Setup() override {
        now_ns += part[3];
        ChSystemNSC::Setup();
    }
};

class Test : public ChFsiBenchmarkTest {
  public:
    Test() : fsi(&sys, &fluid) {
        calls = 0;
        batch = -1;
        auto body = chrono_types::make_shared<ChBody>();
        sys.AddBody(body);
        fsi.SetVerbose(false);
        fsi.AddRigidBody(body, nullptr, false);
        fsi.SetStepSizeCFD(1e-3);
        fsi.SetStepsizeMBD(1e-3);
        fsi.Initialize();
    }
    ChFsiSystem* GetFsiSystem() override { return &fsi; }
    void ExecuteStep() override {
        const long long k = calls;
        part[0] = 100000 + 1000 * k;
        part[1] = 2000000 + 70000 * k * k;
        part[2] = 300000 - 2000 * k;
        part[3] = 500000 + 11000 * k;
        fsi.DoStepDynamics(1e-3);
        out << "1," << id << ',' << calls++;
        for (auto p : part) out << ',' << p;
        out << ',' << fsi.GetTimerStep() << ',' << fsi.GetTimerCFD() << ',' << fsi.GetTimerMBD() << ',' << fsi.GetTimerFSI() << '\n';
    }
    void Row() { out << "2," << id << ',' << batch++ << ',' << calls << ',' << m_timer_step << ',' << m_timer_CFD << ',' << m_timer_MBS << '\n'; }
    void Simulate(int n) {
        ChBenchmarkTest::Simulate(n);
        Row();
    }
    TickSystem sys;
    StubFluid fluid;
    TestFsi fsi;
};

CH_FSI_BM_SIMULATION_LOOP(Loop, Test, 3, 4, 1)
CH_FSI_BM_SIMULATION_ONCE(Once, Test, 2, 5, 1)
struct Cold : public Test {};
struct ColdFixture : public ChFsiBenchmarkFixture<Cold, 0> {
    void BenchmarkCase(benchmark::State& st) override {
        m_test = new Cold;
        batch = 0;
        while (st.KeepRunning()) m_test->Simulate(1);
        Report(st);
    }
};
static benchmark::Entry* cold = benchmark::add([] { return new ColdFixture; });

int main(int, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    const int iterations[3] = {3, 1, 2};
    for (auto e : benchmark::registry()) {
        std::unique_ptr<benchmark::Fixture> f(e->make());
        benchmark::State st(e->iterations ? e->iterations : iterations[id]);
        f->BenchmarkCase(st);
        out << "3," << id++ << ',' << st.counters["Step_Total"] << ',' << st.counters["CFD_Total"] << ',' << st.counters["MBS_Total"] << '\n';
    }
    return 0;
}
CPP
fsi="$root/src/chrono_fsi"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -DCH_API_COMPILE_FSI -I"$tmp" -I"$root/src" -I"$build" -I"$eigen" \
    "$tmp/main.cpp" "$fsi/ChFsiSystem.cpp" "$fsi/ChFsiInterface.cpp" "$fsi/ChFsiFluidSystem.cpp" \
    -o "$tmp/fsi" -L"$build/lib" -lChrono_core -Wl,-rpath,"$build/lib"
"$tmp/fsi" "$out/fsi-benchmark.csv"
