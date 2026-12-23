#!/usr/bin/env bash
# Usage: bash ros-manager.sh BUILD OUT (shared Chrono_core)
# The rate clocks of ChROSManager::Update through the compiled
# ChROSHandler::Advance: five handlers at 0, 10, 7, 30 and 2.5 Hz over steps of
# 0.01 s, steps of zero, a step longer than two periods and a step that makes
# the carried remainder due. ChROSManager.cpp needs the ROS node process, so
# a stand-in of the same name repeats its loop (handler->Advance in
# registration order); Advance and the handler class are the real ones.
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
cat > "$tmp/manager.cpp" <<'CPP'
#include <cstdio>
#include <memory>
#include <vector>
#include "chrono_ros/ChROSHandler.h"

namespace chrono {
namespace ros {
class ChROSBridge {};
// The loop of ChROSManager::Update after its bridge checks.
class ChROSManager {
  public:
    std::vector<std::shared_ptr<ChROSHandler>> handlers;
    void Update(double time, double step) {
        for (auto& handler : handlers)
            handler->Advance(time, step);
    }
};
}  // namespace ros
}  // namespace chrono
using namespace chrono::ros;

struct Probe : ChROSHandler {
    explicit Probe(double rate) : ChROSHandler(rate) {}
    bool Initialize(ChROSBridge&) override { return true; }
    void Tick(double) override { ticked = true; }
    bool ticked = false;
};

int main() {
    ChROSManager manager;
    for (double rate : {0., 10., 7., 30., 2.5})
        manager.handlers.push_back(std::make_shared<Probe>(rate));
    std::vector<double> steps;
    for (int i = 0; i < 40; i++)
        steps.push_back(0.01);
    steps.insert(steps.end(), {0., 0., 0.25, 0.001, 0.0333, 0.0334, 0.1, 0.3, 0.});
    for (int i = 0; i < 30; i++)
        steps.push_back(0.0125);
    double time = 0;
    for (size_t s = 0; s < steps.size(); s++) {
        time += steps[s];
        manager.Update(time, steps[s]);
        for (size_t h = 0; h < manager.handlers.size(); h++) {
            auto probe = std::static_pointer_cast<Probe>(manager.handlers[h]);
            std::printf("%zu,%.17g,%.17g,%zu,%d,%llu,%.17g\n", s, time, steps[s], h, int(probe->ticked),
                        (unsigned long long)probe->GetTickCount(), probe->GetUpdateRate());
            probe->ticked = false;
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCH_API_COMPILE_ROS -I"$root/src" -I"$build" \
    "$tmp/manager.cpp" "$root/src/chrono_ros/ChROSHandler.cpp" -o "$tmp/manager"
"$tmp/manager" > "$out/ros-manager.csv"
