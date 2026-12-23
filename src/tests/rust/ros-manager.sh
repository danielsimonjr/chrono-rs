#!/usr/bin/env bash
# Usage: bash ros-manager.sh BUILD OUT (shared Chrono_core)
# The rate clocks of ChROSManager::Update through the compiled
# ChROSHandler::Advance: five handlers at 0, 10, 7, 30 and 2.5 Hz over steps of
# 0.01 s, steps of zero, a step longer than two periods and a step that makes
# the carried remainder due. The real ChROSManager.cpp and ChROSHandler.cpp
# run against a stand-in ChROSBridge without the ROS node process; the probe
# also checks that Update before Initialize throws.
# OUT/ros-manager.csv: step, time, step size, handler, ticked, tick count,
# update rate.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
tmp=$(mktemp -d "${TMPDIR:-/tmp}/ros-manager.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The real ChROSManager.cpp runs against a stand-in ChROSBridge (no ROS node
# process): it records the calls of Initialize and Update in order.
mkdir -p "$tmp/include/chrono_ros"
cat > "$tmp/include/chrono_ros/ChROSBridge.h" <<'CPP'
#pragma once
#include <cstdio>
#include <string>
namespace chrono {
namespace ros {
class ChROSBridge {
  public:
    explicit ChROSBridge(const std::string&) {}
    void Initialize() { std::fprintf(stderr, "bridge initialize\n"); }
    void Shutdown() {}
    void SetChannelCapacity(size_t, size_t) {}
    bool IsNodeAlive() const { return true; }
    void SetSimTime(double) {}
    void ProcessIncoming() { std::fprintf(stderr, "bridge incoming\n"); }
};
}  // namespace ros
}  // namespace chrono
CPP
cat > "$tmp/manager.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono_ros/ChROSBridge.h"
#include "chrono_ros/ChROSHandler.h"
#include "chrono_ros/ChROSManager.h"
using namespace chrono::ros;

struct Probe : ChROSHandler {
    explicit Probe(double rate, int id) : ChROSHandler(rate), id(id) {}
    bool Initialize(ChROSBridge&) override {
        std::fprintf(stderr, "handler %d initialize\n", id);
        return true;
    }
    void Tick(double) override { ticked = true; }
    bool ticked = false;
    int id;
};

int main() {
    ChROSManager manager;
    bool refused = false;
    try {
        manager.Update(0, 0);  // before Initialize: the C++ throws
    } catch (const std::runtime_error&) {
        refused = true;
    }
    if (!refused)
        return 1;
    std::vector<std::shared_ptr<Probe>> handlers;
    int id = 0;
    for (double rate : {0., 10., 7., 30., 2.5}) {
        handlers.push_back(std::make_shared<Probe>(rate, id++));
        manager.RegisterHandler(handlers.back());
    }
    manager.Initialize();
    std::vector<double> steps;
    for (int i = 0; i < 40; i++)
        steps.push_back(0.01);
    steps.insert(steps.end(), {0., 0., 0.25, 0.001, 0.0333, 0.0334, 0.1, 0.3, 0.});
    for (int i = 0; i < 30; i++)
        steps.push_back(0.0125);
    double time = 0;
    for (size_t s = 0; s < steps.size(); s++) {
        time += steps[s];
        if (!manager.Update(time, steps[s]))
            return 1;
        for (size_t h = 0; h < handlers.size(); h++) {
            auto& probe = handlers[h];
            std::printf("%zu,%.17g,%.17g,%zu,%d,%llu,%.17g\n", s, time, steps[s], h, int(probe->ticked),
                        (unsigned long long)probe->GetTickCount(), probe->GetUpdateRate());
            probe->ticked = false;
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCH_API_COMPILE_ROS -I"$tmp/include" -I"$root/src" -I"$build" \
    "$tmp/manager.cpp" "$root/src/chrono_ros/ChROSManager.cpp" "$root/src/chrono_ros/ChROSHandler.cpp" -o "$tmp/manager"
"$tmp/manager" > "$out/ros-manager.csv" 2> "$tmp/calls.txt"
# Initialize starts the bridge, then the handlers in registration order.
head -6 "$tmp/calls.txt" | tr "\n" " " | grep -q "^bridge initialize handler 0 initialize handler 1 initialize handler 2 initialize handler 3 initialize handler 4 initialize $"
# Every Update processes the inbound samples first.
test "$(grep -c "bridge incoming" "$tmp/calls.txt")" -eq 79
